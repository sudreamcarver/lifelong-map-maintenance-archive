#!/usr/bin/env python3
"""Shared, ROS-independent experiment artifact helpers."""

import gzip
import hashlib
import json
import math
import os
import pathlib


def reference_state_counts(data, occupied_threshold=65):
    """Return seven-state counts for an immutable occupancy grid."""
    counts = [0] * 7
    counts[0] = sum(
        1 for value in data if 0 <= int(value) < occupied_threshold)
    counts[3] = sum(
        1 for value in data if int(value) >= occupied_threshold)
    return counts


def atomic_json(path, value):
    path = pathlib.Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(value, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    os.replace(str(temporary), str(path))


def append_jsonl(path, value):
    with pathlib.Path(path).open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(value, sort_keys=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def grid_metadata(grid):
    orientation = grid.info.origin.orientation
    yaw = 2.0 * math.atan2(orientation.z, orientation.w)
    return {
        "frame_id": grid.header.frame_id,
        "stamp": grid.header.stamp.to_sec(),
        "resolution": float(grid.info.resolution),
        "width": int(grid.info.width),
        "height": int(grid.info.height),
        "origin": [
            float(grid.info.origin.position.x),
            float(grid.info.origin.position.y),
            yaw,
        ],
    }


def grid_payload(grid):
    value = grid_metadata(grid)
    value["data"] = list(grid.data)
    return value


def write_grid(path, grid):
    path = pathlib.Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    with gzip.open(str(temporary), "wt", encoding="utf-8") as stream:
        json.dump(grid_payload(grid), stream, separators=(",", ":"))
    os.replace(str(temporary), str(path))


def read_grid(path):
    with gzip.open(str(path), "rt", encoding="utf-8") as stream:
        return json.load(stream)


def grid_hash(grid):
    return grid_payload_hash(grid_payload(grid))


def grid_payload_hash(payload):
    digest = hashlib.sha256()
    metadata = {
        key: payload[key]
        for key in ("frame_id", "stamp", "resolution", "width", "height",
                    "origin")
    }
    # A replay started at another ROS time must still produce the same map
    # identity. Timestamps belong to the session record, not map content.
    metadata.pop("stamp", None)
    digest.update(json.dumps(metadata, sort_keys=True).encode("utf-8"))
    digest.update(bytes(
        (int(value) + 1) & 0xFF for value in payload["data"]))
    return digest.hexdigest()


def compatible(a, b):
    if a is None or b is None:
        return False
    return (
        int(a["width"]) == int(b["width"])
        and int(a["height"]) == int(b["height"])
        and abs(float(a["resolution"]) - float(b["resolution"])) < 1e-9
        and all(abs(float(x) - float(y)) < 1e-6
                for x, y in zip(a["origin"], b["origin"]))
    )


def cell_center(metadata, cell_id):
    width = int(metadata["width"])
    column, row = int(cell_id) % width, int(cell_id) // width
    resolution = float(metadata["resolution"])
    local_x = (column + 0.5) * resolution
    local_y = (row + 0.5) * resolution
    origin_x, origin_y, yaw = metadata["origin"]
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return (
        origin_x + cosine * local_x - sine * local_y,
        origin_y + sine * local_x + cosine * local_y,
    )


def footprint_cells(metadata, pose, size):
    """Rasterize an oriented rectangular footprint using cell centres."""
    center_x, center_y = float(pose["x"]), float(pose["y"])
    yaw = float(pose.get("yaw", 0.0))
    half_x, half_y = float(size["x"]) / 2.0, float(size["y"]) / 2.0
    cosine, sine = math.cos(yaw), math.sin(yaw)
    result = set()
    count = int(metadata["width"]) * int(metadata["height"])
    for cell_id in range(count):
        world_x, world_y = cell_center(metadata, cell_id)
        dx, dy = world_x - center_x, world_y - center_y
        local_x = cosine * dx + sine * dy
        local_y = -sine * dx + cosine * dy
        if abs(local_x) <= half_x and abs(local_y) <= half_y:
            result.add(cell_id)
    return result


def boundary_cells(cells, width, height):
    """Return the one-cell interior boundary of a rasterized region."""
    cells = set(cells)
    boundary = set()
    for cell_id in cells:
        column, row = cell_id % width, cell_id // width
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            neighbor_column, neighbor_row = column + dx, row + dy
            if (not 0 <= neighbor_column < width
                    or not 0 <= neighbor_row < height
                    or neighbor_row * width + neighbor_column not in cells):
                boundary.add(cell_id)
                break
    return boundary


def dilate(cells, width, height, radius):
    if radius <= 0:
        return set(cells)
    output = set()
    for cell_id in cells:
        column, row = cell_id % width, cell_id // width
        for dy in range(-radius, radius + 1):
            neighbor_row = row + dy
            if not 0 <= neighbor_row < height:
                continue
            for dx in range(-radius, radius + 1):
                neighbor_column = column + dx
                if 0 <= neighbor_column < width:
                    output.add(neighbor_row * width + neighbor_column)
    return output


def boundary_bands(reference, radius):
    """Return free-side and occupied-side tolerance bands."""
    if radius <= 0:
        return set(), set()
    width, height = int(reference["width"]), int(reference["height"])
    data = reference["data"]
    free_side, occupied_side = set(), set()
    for cell_id, value in enumerate(data):
        if value < 0:
            continue
        is_occupied = value >= 65
        is_free = value < 50
        if not (is_occupied or is_free):
            continue
        column, row = cell_id % width, cell_id // width
        found = False
        for dy in range(-radius, radius + 1):
            neighbor_row = row + dy
            if not 0 <= neighbor_row < height:
                continue
            for dx in range(-radius, radius + 1):
                neighbor_column = column + dx
                if not 0 <= neighbor_column < width:
                    continue
                neighbor = data[neighbor_row * width + neighbor_column]
                if ((is_free and neighbor >= 65)
                        or (is_occupied and 0 <= neighbor < 50)):
                    found = True
                    break
            if found:
                break
        if found:
            (occupied_side if is_occupied else free_side).add(cell_id)
    return free_side, occupied_side


def classification_counts(predicted, target, width, height, tolerance=0):
    predicted, target = set(predicted), set(target)
    if tolerance <= 0:
        true_positive = len(predicted & target)
        false_positive = len(predicted - target)
        false_negative = len(target - predicted)
        matched_target = true_positive
    else:
        target_band = dilate(target, width, height, tolerance)
        predicted_band = dilate(predicted, width, height, tolerance)
        true_positive = len(predicted & target_band)
        false_positive = len(predicted - target_band)
        false_negative = len(target - predicted_band)
        matched_target = len(target & predicted_band)
    precision = true_positive / len(predicted) if predicted else 1.0
    recall = matched_target / len(target) if target else 1.0
    f1 = (2.0 * precision * recall / (precision + recall)
          if precision + recall else 0.0)
    # For tolerant matching, predicted and target matches are symmetric but
    # need not be the same cardinality. Derive the Jaccard-equivalent score
    # from their symmetric F1 instead of silently reusing strict overlap.
    iou = f1 / (2.0 - f1) if f1 < 2.0 else 1.0
    return {
        "tp": true_positive,
        "fp": false_positive,
        "fn": false_negative,
        "precision": precision,
        "recall": recall,
        "f1": f1,
        "iou": iou,
    }
