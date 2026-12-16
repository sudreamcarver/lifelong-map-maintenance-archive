#!/usr/bin/env python3
"""Evaluate one spawned box against maintained occupancy-grid outputs."""

import csv
import json
import math
import os
import pathlib
import statistics
import threading

import rospy
import tf
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class BoxExperimentEvaluator:
    COLUMNS = [
        "session_id", "start_time", "end_time", "gt_present",
        "boundary_session", "tp", "fp", "fn", "precision", "recall",
        "f1", "iou", "ghost_cells", "ghost_area_m2",
        "background_fp_cells", "stable_commit_cells", "false_stable_commit",
        "global_added_cells", "global_removed_cells",
        "global_modified_area_m2", "unexpected_map_version_change",
        "boundary_added_cells", "boundary_removed_cells",
        "effective_global_added_cells", "effective_global_removed_cells",
        "effective_global_modified_area_m2",
        "box_hit_endpoints", "box_hit_scans",
        "box_observed_cells", "revisit_surface_count",
        "revisited_cells", "new_observed_cells", "revisit_cell_iou",
        "candidate_cells", "candidate_detected",
        "candidate_detected_this_session",
        "candidate_recovered_this_session", "candidate_promoted",
        "semi_static_promoted", "reference_committed",
        "planning_promotion_latency_s", "reference_commit_latency_s",
        "map_version", "delta_entries", "scan_count", "update_ms",
    ]

    STABLE_FREE = 0
    ADD_CANDIDATE = 1
    SEMI_STATIC_OCCUPIED = 2
    STABLE_OCCUPIED = 3

    def __init__(self):
        self.lock = threading.Lock()
        self.reference = None
        self.free_boundary_tolerance = set()
        self.occupied_boundary_tolerance = set()
        self.planning = None
        self.localization = None
        self.box = None
        self.spawn_time = None
        self.delete_time = None
        self.events = []
        self.rows = []
        self.detection_latency = None
        self.recovery_latency = None
        self.maximum_iou = 0.0
        self.max_ghost_area = 0.0
        self.false_stable_commit = False
        self.max_global_added = 0
        self.max_global_removed = 0
        self.max_global_modified_area = 0.0
        self.max_boundary_added = 0
        self.max_boundary_removed = 0
        self.max_effective_global_added = 0
        self.max_effective_global_removed = 0
        self.max_effective_global_modified_area = 0.0
        self.unexpected_map_version_change = False
        self.box_hit_endpoints = 0
        self.box_hit_scans = 0
        self.total_box_hit_endpoints = 0
        self.total_box_hit_scans = 0
        self.box_hit_cells_by_surface = {}
        self.last_cells_by_surface = {}
        self.revisit_ious = []
        self.surface_revisit_ious = {
            "west": [], "east": [], "south": [], "north": []}
        self.pending_deltas = {}
        self.candidate_cells = set()
        self.active_box_cells = set()
        self.candidate_detection_latency = None
        self.candidate_recovery_latency = None
        self.max_candidate_cells = 0
        self.candidate_was_detected = False
        self.candidate_was_recovered = False
        self.candidate_promoted = False
        self.semi_static_promoted = False
        self.reference_committed = False
        self.planning_promotion_latency = None
        self.reference_commit_latency = None
        self.tf_listener = tf.TransformListener()
        self.roi_margin = float(rospy.get_param("~roi_margin", 0.5))
        self.detection_recall = float(
            rospy.get_param("~detection_recall", 0.5))
        self.recovery_area = float(
            rospy.get_param("~recovery_area", 0.01))
        self.candidate_min_cells = max(
            1, int(rospy.get_param("~candidate_min_cells", 3)))
        self.boundary_tolerance_cells = max(
            0, int(rospy.get_param("~boundary_tolerance_cells", 1)))
        self.result_dir = pathlib.Path(
            rospy.get_param("~result_dir")).expanduser().resolve()
        self.result_dir.mkdir(parents=True, exist_ok=True)
        (self.result_dir / "maps").mkdir(exist_ok=True)
        (self.result_dir / "truth").mkdir(exist_ok=True)
        self.csv_path = self.result_dir / "session_metrics.csv"
        self.delta_path = self.result_dir / "semantic_deltas.jsonl"
        if self.csv_path.exists():
            raise RuntimeError("result already exists: {}".format(self.csv_path))
        with self.csv_path.open("x", newline="", encoding="utf-8") as stream:
            csv.DictWriter(stream, fieldnames=self.COLUMNS).writeheader()
        self.delta_path.touch(exist_ok=False)

        rospy.Subscriber("/map", OccupancyGrid, self.reference_callback,
                         queue_size=1)
        rospy.Subscriber("/lifelong_map_update/planning_map", OccupancyGrid,
                         self.planning_callback, queue_size=1)
        rospy.Subscriber("/lifelong_map_update/localization_map", OccupancyGrid,
                         self.localization_callback, queue_size=1)
        rospy.Subscriber("/experiment/ground_truth_event", String,
                         self.event_callback, queue_size=10)
        rospy.Subscriber("/lifelong_map_update/session_result", String,
                         self.session_callback, queue_size=10)
        rospy.Subscriber("/lifelong_map_update/semantic_delta", String,
                         self.delta_callback, queue_size=10)
        rospy.Subscriber("/scan", LaserScan, self.scan_callback, queue_size=50)
        rospy.loginfo("Box evaluator output: %s", self.result_dir)
        self.write_summary()

    def reference_callback(self, message):
        with self.lock:
            if self.reference is None:
                self.reference = message
                (self.free_boundary_tolerance,
                 self.occupied_boundary_tolerance) = (
                    self.reference_boundary_tolerance(message))

    def planning_callback(self, message):
        with self.lock:
            self.planning = message

    def localization_callback(self, message):
        with self.lock:
            self.localization = message

    def event_callback(self, message):
        try:
            event = json.loads(message.data)
        except (TypeError, ValueError) as exception:
            rospy.logerr("Invalid ground-truth event: %s", exception)
            return
        if not event.get("success", False):
            return
        operation = event.get("operation")
        with self.lock:
            self.events.append(event)
            if operation == "spawn":
                self.box = event
                self.spawn_time = float(event["event_time"])
                self.delete_time = None
                self.box_hit_cells_by_surface = {}
                self.last_cells_by_surface = {}
                self.revisit_ious = []
                self.surface_revisit_ious = {
                    "west": [], "east": [], "south": [], "north": []}
            elif operation == "delete":
                self.delete_time = float(event["event_time"])
            self.write_json_atomic(self.result_dir / "events.json", self.events)
            self.write_summary()

    def session_callback(self, message):
        try:
            result = json.loads(message.data)
        except (TypeError, ValueError) as exception:
            rospy.logerr("Invalid session result: %s", exception)
            return
        # Maps are published immediately before session_result. A short timer
        # lets callbacks from the other TCPROS connections catch up.
        rospy.Timer(rospy.Duration(0.2),
                    lambda _event: self.evaluate(result), oneshot=True)

    def delta_callback(self, message):
        try:
            delta = json.loads(message.data)
        except (TypeError, ValueError) as exception:
            rospy.logerr("Invalid semantic delta: %s", exception)
            return
        with self.lock:
            session_id = int(delta.get("source_session_id", -1))
            if session_id >= 0:
                self.pending_deltas.setdefault(session_id, []).append(delta)
            with self.delta_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(delta, sort_keys=True) + "\n")
                stream.flush()
                os.fsync(stream.fileno())

    def scan_callback(self, message):
        with self.lock:
            box = self.box
            spawn_time = self.spawn_time
            delete_time = self.delete_time
            reference = self.reference
        stamp = message.header.stamp.to_sec()
        if (box is None or spawn_time is None or stamp < spawn_time
                or (delete_time is not None and stamp >= delete_time)):
            return
        try:
            translation, rotation = self.tf_listener.lookupTransform(
                "map", message.header.frame_id, message.header.stamp)
        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException):
            return
        sensor_yaw = tf.transformations.euler_from_quaternion(rotation)[2]
        hit_count = 0
        hit_cells_by_surface = {}
        for index, distance in enumerate(message.ranges):
            if (not math.isfinite(distance) or distance < message.range_min
                    or distance >= message.range_max):
                continue
            angle = sensor_yaw + message.angle_min + index * message.angle_increment
            endpoint_x = translation[0] + math.cos(angle) * distance
            endpoint_y = translation[1] + math.sin(angle) * distance
            if self.point_in_box(endpoint_x, endpoint_y, box):
                hit_count += 1
                cell_id = (self.world_to_cell(
                    reference, endpoint_x, endpoint_y)
                    if reference is not None else None)
                if cell_id is not None:
                    surface = self.box_surface(
                        endpoint_x, endpoint_y, box)
                    hit_cells_by_surface.setdefault(surface, set()).add(
                        cell_id)
        if hit_count:
            with self.lock:
                self.box_hit_endpoints += hit_count
                self.box_hit_scans += 1
                self.total_box_hit_endpoints += hit_count
                self.total_box_hit_scans += 1
                for surface, cell_ids in hit_cells_by_surface.items():
                    self.box_hit_cells_by_surface.setdefault(
                        surface, set()).update(cell_ids)

    @staticmethod
    def point_in_box(world_x, world_y, box):
        pose, size = box["pose"], box["size"]
        dx = world_x - float(pose["x"])
        dy = world_y - float(pose["y"])
        yaw = float(pose.get("yaw", 0.0))
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        return (abs(local_x) <= float(size["x"]) / 2.0
                and abs(local_y) <= float(size["y"]) / 2.0)

    @staticmethod
    def box_surface(world_x, world_y, box):
        pose, size = box["pose"], box["size"]
        dx = world_x - float(pose["x"])
        dy = world_y - float(pose["y"])
        yaw = float(pose.get("yaw", 0.0))
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        distance_x = abs(abs(local_x) - float(size["x"]) / 2.0)
        distance_y = abs(abs(local_y) - float(size["y"]) / 2.0)
        if distance_x < distance_y:
            return "east" if local_x >= 0.0 else "west"
        return "north" if local_y >= 0.0 else "south"

    @staticmethod
    def compatible(first, second):
        return (first is not None and second is not None
                and first.info.width == second.info.width
                and first.info.height == second.info.height
                and abs(first.info.resolution - second.info.resolution) < 1e-9)

    @staticmethod
    def map_yaw(grid):
        q = grid.info.origin.orientation
        return 2.0 * math.atan2(q.z, q.w)

    @classmethod
    def cell_center(cls, grid, cell_id):
        width = int(grid.info.width)
        column, row = cell_id % width, cell_id // width
        local_x = (column + 0.5) * grid.info.resolution
        local_y = (row + 0.5) * grid.info.resolution
        yaw = cls.map_yaw(grid)
        origin = grid.info.origin.position
        return (origin.x + math.cos(yaw) * local_x - math.sin(yaw) * local_y,
                origin.y + math.sin(yaw) * local_x + math.cos(yaw) * local_y)

    @classmethod
    def world_to_cell(cls, grid, world_x, world_y):
        yaw = cls.map_yaw(grid)
        origin = grid.info.origin.position
        dx, dy = world_x - origin.x, world_y - origin.y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        column = int(math.floor(local_x / grid.info.resolution))
        row = int(math.floor(local_y / grid.info.resolution))
        if (column < 0 or row < 0
                or column >= int(grid.info.width)
                or row >= int(grid.info.height)):
            return None
        return row * int(grid.info.width) + column

    def compute_revisit_metrics(self, current):
        observed = set()
        intersections, unions = set(), set()
        new_cells = set()
        comparisons = 0
        for surface, cells in current.items():
            observed.update(cells)
            previous = self.last_cells_by_surface.get(surface)
            if previous is not None:
                intersection = cells & previous
                union = cells | previous
                intersections.update(intersection)
                unions.update(union)
                new_cells.update(cells - previous)
                iou = self.ratio(len(intersection), len(union))
                self.surface_revisit_ious[surface].append(iou)
                comparisons += 1
            else:
                new_cells.update(cells)
            self.last_cells_by_surface[surface] = set(cells)
        revisit_iou = (self.ratio(len(intersections), len(unions))
                       if comparisons else "")
        if revisit_iou != "":
            self.revisit_ious.append(revisit_iou)
        return {
            "box_observed_cells": len(observed),
            "revisit_surface_count": comparisons,
            "revisited_cells": len(intersections),
            "new_observed_cells": len(new_cells),
            "revisit_cell_iou": revisit_iou,
        }

    def box_masks(self, grid):
        pose = self.box["pose"]
        size = self.box["size"]
        center_x, center_y = float(pose["x"]), float(pose["y"])
        yaw = float(pose.get("yaw", 0.0))
        half_x, half_y = float(size["x"]) / 2.0, float(size["y"]) / 2.0
        strict, roi = set(), set()
        cosine, sine = math.cos(yaw), math.sin(yaw)
        for cell_id in range(len(grid.data)):
            world_x, world_y = self.cell_center(grid, cell_id)
            dx, dy = world_x - center_x, world_y - center_y
            local_x = cosine * dx + sine * dy
            local_y = -sine * dx + cosine * dy
            if abs(local_x) <= half_x and abs(local_y) <= half_y:
                strict.add(cell_id)
            if (abs(local_x) <= half_x + self.roi_margin
                    and abs(local_y) <= half_y + self.roi_margin):
                roi.add(cell_id)
        return strict, roi

    def candidate_boundary(self, grid):
        """Return cells close to the physical surface of the test box.

        A 2-D lidar observes obstacle surfaces rather than the filled interior
        of a model.  One-cell tolerance also covers rasterization when a box
        edge falls between two grid-cell centers.
        """
        if self.box is None:
            return set()
        pose, size = self.box["pose"], self.box["size"]
        center_x, center_y = float(pose["x"]), float(pose["y"])
        yaw = float(pose.get("yaw", 0.0))
        half_x, half_y = float(size["x"]) / 2.0, float(size["y"]) / 2.0
        tolerance = 1.5 * float(grid.info.resolution)
        cosine, sine = math.cos(yaw), math.sin(yaw)
        boundary = set()
        for cell_id in range(len(grid.data)):
            world_x, world_y = self.cell_center(grid, cell_id)
            dx, dy = world_x - center_x, world_y - center_y
            local_x = cosine * dx + sine * dy
            local_y = -sine * dx + cosine * dy
            inside_expanded = (
                abs(local_x) <= half_x + tolerance
                and abs(local_y) <= half_y + tolerance)
            distance_to_surface = min(
                abs(abs(local_x) - half_x),
                abs(abs(local_y) - half_y))
            if inside_expanded and distance_to_surface <= tolerance:
                boundary.add(cell_id)
        return boundary

    def reference_boundary_tolerance(self, grid):
        """Return free- and occupied-side bands around reference boundaries.

        The bands are used only by the evaluator.  Raw map differences remain
        available, while one-cell rasterization/alignment differences can be
        reported separately from effective changes in open space.
        """
        radius = self.boundary_tolerance_cells
        if radius <= 0:
            return set(), set()
        width, height = int(grid.info.width), int(grid.info.height)
        free_side, occupied_side = set(), set()
        for cell_id, value in enumerate(grid.data):
            if value < 0:
                continue
            column, row = cell_id % width, cell_id // width
            is_occupied = value >= 65
            is_free = value < 50
            if not (is_occupied or is_free):
                continue
            opposite_found = False
            for dy in range(-radius, radius + 1):
                neighbor_row = row + dy
                if neighbor_row < 0 or neighbor_row >= height:
                    continue
                for dx in range(-radius, radius + 1):
                    if dx == 0 and dy == 0:
                        continue
                    neighbor_column = column + dx
                    if neighbor_column < 0 or neighbor_column >= width:
                        continue
                    neighbor = grid.data[
                        neighbor_row * width + neighbor_column]
                    if ((is_free and neighbor >= 65)
                            or (is_occupied and 0 <= neighbor < 50)):
                        opposite_found = True
                        break
                if opposite_found:
                    break
            if opposite_found:
                (occupied_side if is_occupied else free_side).add(cell_id)
        return free_side, occupied_side

    def apply_candidate_deltas(self, session_id, end_time, boundary):
        detected_this_session = False
        recovered_this_session = False
        for delta in self.pending_deltas.pop(session_id, []):
            for entry in delta.get("entries", []):
                cell_id = int(entry["cell_id"])
                if cell_id not in boundary:
                    continue
                new_state = int(entry["new_publish_state"])
                if new_state == self.ADD_CANDIDATE:
                    self.candidate_cells.add(cell_id)
                else:
                    self.candidate_cells.discard(cell_id)
                if new_state == self.STABLE_FREE:
                    self.active_box_cells.discard(cell_id)
                else:
                    self.active_box_cells.add(cell_id)
                if new_state in (self.SEMI_STATIC_OCCUPIED,
                                 self.STABLE_OCCUPIED):
                    self.candidate_promoted = True
                if (new_state == self.SEMI_STATIC_OCCUPIED
                        and not self.semi_static_promoted):
                    self.semi_static_promoted = True
                    if self.spawn_time is not None:
                        self.planning_promotion_latency = (
                            end_time - self.spawn_time)
                if (new_state == self.STABLE_OCCUPIED
                        and int(entry.get("new_reference_state", 0)) == 1
                        and int(entry.get("old_reference_state", 0)) != 1
                        and not self.reference_committed):
                    self.reference_committed = True
                    if self.spawn_time is not None:
                        self.reference_commit_latency = (
                            end_time - self.spawn_time)

        candidate_count = len(self.candidate_cells & boundary)
        self.max_candidate_cells = max(self.max_candidate_cells,
                                       candidate_count)
        if (not self.candidate_was_detected
                and self.spawn_time is not None
                and end_time >= self.spawn_time
                and candidate_count >= self.candidate_min_cells):
            self.candidate_was_detected = True
            self.candidate_detection_latency = end_time - self.spawn_time
            detected_this_session = True
        if (self.candidate_was_detected
                and not self.candidate_was_recovered
                and self.delete_time is not None
                and end_time >= self.delete_time
                and not (self.active_box_cells & boundary)):
            self.candidate_was_recovered = True
            self.candidate_recovery_latency = end_time - self.delete_time
            recovered_this_session = True
        return (candidate_count, detected_this_session,
                recovered_this_session)

    def evaluate(self, result):
        with self.lock:
            if self.reference is None:
                rospy.logwarn("Skipping session metric without reference map")
                return
            if not self.compatible(self.reference, self.planning):
                rospy.logerr("Planning map geometry differs from reference")
                return
            if not self.compatible(self.reference, self.localization):
                rospy.logerr("Localization map geometry differs from reference")
                return

            strict, roi = (self.box_masks(self.reference)
                           if self.box is not None else (set(), set()))
            candidate_boundary = self.candidate_boundary(self.reference)
            ref_free = {cell_id for cell_id in roi
                        if 0 <= self.reference.data[cell_id] < 50}
            predicted = {cell_id for cell_id in ref_free
                         if self.planning.data[cell_id] >= 65}
            stable = {cell_id for cell_id in ref_free
                      if self.localization.data[cell_id] >= 65}
            start_time = float(result["start_time"])
            end_time = float(result["end_time"])
            boundary = (self.spawn_time is not None
                        and ((start_time < self.spawn_time < end_time)
                        or (self.delete_time is not None
                            and start_time < self.delete_time < end_time))
                        )
            present = (self.spawn_time is not None
                       and end_time >= self.spawn_time
                       and (self.delete_time is None
                            or end_time < self.delete_time))
            target = strict & ref_free
            tp = len(predicted & target) if present else 0
            fp = len(predicted - target) if present else 0
            fn = len(target - predicted) if present else 0
            precision = self.ratio(tp, tp + fp) if present else ""
            recall = self.ratio(tp, tp + fn) if present else ""
            f1 = (self.ratio(2.0 * precision * recall, precision + recall)
                  if present and precision != "" and recall != "" else "")
            iou = self.ratio(tp, tp + fp + fn) if present else ""
            ghost_cells = len(predicted) if not present else 0
            ghost_area = ghost_cells * self.reference.info.resolution ** 2
            background_fp = len(predicted - target)
            stable_cells = len(stable & target)
            false_commit = stable_cells > 0
            added_cells = {
                cell_id for cell_id, value in enumerate(self.reference.data)
                if 0 <= value < 50 and self.localization.data[cell_id] >= 65}
            removed_cells = {
                cell_id for cell_id, value in enumerate(self.reference.data)
                if value >= 65 and 0 <= self.localization.data[cell_id] < 50}
            global_added = len(added_cells)
            global_removed = len(removed_cells)
            global_modified_area = ((global_added + global_removed)
                                    * self.reference.info.resolution ** 2)
            free_boundary = self.free_boundary_tolerance
            occupied_boundary = self.occupied_boundary_tolerance
            boundary_added = len(added_cells & free_boundary)
            boundary_removed = len(removed_cells & occupied_boundary)
            effective_added = global_added - boundary_added
            effective_removed = global_removed - boundary_removed
            effective_modified_area = (
                (effective_added + effective_removed)
                * self.reference.info.resolution ** 2)
            unexpected_version = int(result["map_version"]) != 0
            box_hit_endpoints = self.box_hit_endpoints
            box_hit_scans = self.box_hit_scans
            box_hit_cells_by_surface = self.box_hit_cells_by_surface
            self.box_hit_endpoints = 0
            self.box_hit_scans = 0
            self.box_hit_cells_by_surface = {}
            revisit = self.compute_revisit_metrics(
                box_hit_cells_by_surface)
            session_id = int(result["session_id"])
            candidate_cells, candidate_detected_now, candidate_recovered_now = (
                self.apply_candidate_deltas(
                    session_id, end_time, candidate_boundary))

            if present and not boundary:
                self.maximum_iou = max(self.maximum_iou, float(iou or 0.0))
                if (self.detection_latency is None and recall != ""
                        and recall >= self.detection_recall):
                    self.detection_latency = end_time - self.spawn_time
            if not present and self.delete_time is not None and not boundary:
                self.max_ghost_area = max(self.max_ghost_area, ghost_area)
                if (self.detection_latency is not None
                        and self.recovery_latency is None
                        and ghost_area <= self.recovery_area):
                    self.recovery_latency = end_time - self.delete_time
            self.false_stable_commit |= false_commit
            self.max_global_added = max(self.max_global_added, global_added)
            self.max_global_removed = max(self.max_global_removed,
                                          global_removed)
            self.max_global_modified_area = max(
                self.max_global_modified_area, global_modified_area)
            self.max_boundary_added = max(
                self.max_boundary_added, boundary_added)
            self.max_boundary_removed = max(
                self.max_boundary_removed, boundary_removed)
            self.max_effective_global_added = max(
                self.max_effective_global_added, effective_added)
            self.max_effective_global_removed = max(
                self.max_effective_global_removed, effective_removed)
            self.max_effective_global_modified_area = max(
                self.max_effective_global_modified_area,
                effective_modified_area)
            self.unexpected_map_version_change |= unexpected_version

            row = {
                "session_id": int(result["session_id"]),
                "start_time": start_time,
                "end_time": end_time,
                "gt_present": int(present),
                "boundary_session": int(boundary),
                "tp": tp, "fp": fp, "fn": fn,
                "precision": precision, "recall": recall,
                "f1": f1, "iou": iou,
                "ghost_cells": ghost_cells,
                "ghost_area_m2": ghost_area,
                "background_fp_cells": background_fp,
                "stable_commit_cells": stable_cells,
                "false_stable_commit": int(false_commit),
                "global_added_cells": global_added,
                "global_removed_cells": global_removed,
                "global_modified_area_m2": global_modified_area,
                "unexpected_map_version_change": int(unexpected_version),
                "boundary_added_cells": boundary_added,
                "boundary_removed_cells": boundary_removed,
                "effective_global_added_cells": effective_added,
                "effective_global_removed_cells": effective_removed,
                "effective_global_modified_area_m2":
                    effective_modified_area,
                "box_hit_endpoints": box_hit_endpoints,
                "box_hit_scans": box_hit_scans,
                **revisit,
                "candidate_cells": candidate_cells,
                "candidate_detected": int(self.candidate_was_detected),
                "candidate_detected_this_session":
                    int(candidate_detected_now),
                "candidate_recovered_this_session":
                    int(candidate_recovered_now),
                "candidate_promoted": int(self.candidate_promoted),
                "semi_static_promoted": int(self.semi_static_promoted),
                "reference_committed": int(self.reference_committed),
                "planning_promotion_latency_s":
                    self.planning_promotion_latency,
                "reference_commit_latency_s": self.reference_commit_latency,
                "map_version": int(result["map_version"]),
                "delta_entries": int(result["delta_entries"]),
                "scan_count": int(result["scan_count"]),
                "update_ms": float(result["update_ms"]),
            }
            self.rows.append(row)
            with self.csv_path.open("a", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=self.COLUMNS)
                writer.writerow(row)
                stream.flush()
                os.fsync(stream.fileno())
            session = session_id
            self.write_pgm(self.result_dir / "maps" /
                           "planning_{:04d}.pgm".format(session), self.planning)
            self.write_pgm(self.result_dir / "maps" /
                           "localization_{:04d}.pgm".format(session),
                           self.localization)
            self.write_mask(self.result_dir / "truth" /
                            "box_{:04d}.pgm".format(session),
                            self.reference, target if present else set())
            self.write_summary()
            rospy.loginfo(
                "METRIC session=%d present=%d boundary=%d iou=%s ghost=%.4f "
                "stable_cells=%d candidates=%d", session, present, boundary,
                "{:.3f}".format(iou) if iou != "" else "n/a",
                ghost_area, stable_cells, candidate_cells)

    @staticmethod
    def ratio(numerator, denominator):
        return float(numerator) / denominator if denominator else 0.0

    def write_summary(self):
        summary = {
            "schema_version": "1.0",
            "class": ("static" if self.spawn_time is None
                      else ("persistent_addition"
                            if self.delete_time is None
                            else "transient_addition")),
            "spawn_time": self.spawn_time,
            "delete_time": self.delete_time,
            "evaluated_sessions": len(self.rows),
            "detection_latency_s": self.detection_latency,
            "recovery_latency_s": self.recovery_latency,
            "candidate_detection_latency_s":
                self.candidate_detection_latency,
            "candidate_recovery_latency_s":
                self.candidate_recovery_latency,
            "candidate_detected": self.candidate_was_detected,
            "candidate_recovered": self.candidate_was_recovered,
            "candidate_min_cells": self.candidate_min_cells,
            "max_candidate_cells": self.max_candidate_cells,
            "candidate_promoted": self.candidate_promoted,
            "semi_static_promoted": self.semi_static_promoted,
            "reference_committed": self.reference_committed,
            "planning_promotion_latency_s": self.planning_promotion_latency,
            "reference_commit_latency_s": self.reference_commit_latency,
            "maximum_iou": self.maximum_iou,
            "max_ghost_area_m2": self.max_ghost_area,
            "false_stable_commit": self.false_stable_commit,
            "max_global_added_cells": self.max_global_added,
            "max_global_removed_cells": self.max_global_removed,
            "max_global_modified_area_m2": self.max_global_modified_area,
            "boundary_tolerance_cells": self.boundary_tolerance_cells,
            "boundary_tolerance_m": (
                self.boundary_tolerance_cells
                * self.reference.info.resolution
                if self.reference is not None else None),
            "max_boundary_added_cells": self.max_boundary_added,
            "max_boundary_removed_cells": self.max_boundary_removed,
            "max_effective_global_added_cells":
                self.max_effective_global_added,
            "max_effective_global_removed_cells":
                self.max_effective_global_removed,
            "max_effective_global_modified_area_m2":
                self.max_effective_global_modified_area,
            "unexpected_map_version_change":
                self.unexpected_map_version_change,
            "total_box_hit_endpoints": self.total_box_hit_endpoints,
            "total_box_hit_scans": self.total_box_hit_scans,
            "revisit_comparisons": len(self.revisit_ious),
            "mean_revisit_cell_iou": (
                statistics.mean(self.revisit_ious)
                if self.revisit_ious else None),
            "median_revisit_cell_iou": (
                statistics.median(self.revisit_ious)
                if self.revisit_ious else None),
            "surface_mean_revisit_cell_iou": {
                surface: (statistics.mean(values) if values else None)
                for surface, values in self.surface_revisit_ious.items()
            },
        }
        self.write_json_atomic(self.result_dir / "event_metrics.json", summary)

    @staticmethod
    def write_json_atomic(path, value):
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n",
                             encoding="utf-8")
        os.replace(str(temporary), str(path))

    @staticmethod
    def pixel(value):
        if value < 0:
            return 205
        if value >= 65:
            return 0
        return 254

    @classmethod
    def write_pgm(cls, path, grid):
        # PGM rows are top-to-bottom; OccupancyGrid rows are bottom-to-top.
        width, height = int(grid.info.width), int(grid.info.height)
        pixels = bytearray()
        for row in range(height - 1, -1, -1):
            offset = row * width
            pixels.extend(cls.pixel(grid.data[offset + column])
                          for column in range(width))
        with path.open("wb") as stream:
            stream.write("P5\n{} {}\n255\n".format(width, height).encode("ascii"))
            stream.write(pixels)

    @staticmethod
    def write_mask(path, grid, occupied):
        width, height = int(grid.info.width), int(grid.info.height)
        pixels = bytearray()
        for row in range(height - 1, -1, -1):
            offset = row * width
            pixels.extend(0 if offset + column in occupied else 254
                          for column in range(width))
        with path.open("wb") as stream:
            stream.write("P5\n{} {}\n255\n".format(width, height).encode("ascii"))
            stream.write(pixels)


def main():
    rospy.init_node("box_experiment_evaluator")
    BoxExperimentEvaluator()
    rospy.spin()


if __name__ == "__main__":
    main()
