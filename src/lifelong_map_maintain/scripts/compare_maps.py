#!/usr/bin/env python3
"""Compare two ROS map_server YAML maps using occupancy-grid semantics."""

import argparse
import csv
import math
import pathlib
import sys

import yaml
from PIL import Image


STATE_NAMES = ("free", "unknown", "occupied")
FREE, UNKNOWN, OCCUPIED = range(3)


def load_map(yaml_path):
    yaml_path = pathlib.Path(yaml_path).expanduser().resolve()
    with yaml_path.open("r", encoding="utf-8") as stream:
        metadata = yaml.safe_load(stream)
    required = ("image", "resolution", "origin", "negate",
                "occupied_thresh", "free_thresh")
    missing = [key for key in required if key not in metadata]
    if missing:
        raise ValueError("{} missing keys: {}".format(
            yaml_path, ", ".join(missing)))

    image_path = pathlib.Path(str(metadata["image"])).expanduser()
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    image_path = image_path.resolve()
    image = Image.open(str(image_path)).convert("L")
    pixels = list(image.get_flattened_data()) if hasattr(
        image, "get_flattened_data") else list(image.getdata())

    occupied_thresh = float(metadata["occupied_thresh"])
    free_thresh = float(metadata["free_thresh"])
    if not 0.0 <= free_thresh < occupied_thresh <= 1.0:
        raise ValueError("invalid free/occupied thresholds in {}".format(
            yaml_path))
    negate = bool(int(metadata["negate"]))
    states = []
    for pixel in pixels:
        probability = pixel / 255.0 if negate else (255 - pixel) / 255.0
        if probability > occupied_thresh:
            states.append(OCCUPIED)
        elif probability < free_thresh:
            states.append(FREE)
        else:
            states.append(UNKNOWN)

    origin = metadata["origin"]
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise ValueError("origin must be [x, y, yaw] in {}".format(yaml_path))
    resolution = float(metadata["resolution"])
    if resolution <= 0.0:
        raise ValueError("resolution must be positive in {}".format(yaml_path))
    return {
        "yaml_path": yaml_path,
        "image_path": image_path,
        "width": image.width,
        "height": image.height,
        "resolution": resolution,
        "origin": tuple(float(value) for value in origin),
        "states": states,
    }


def require_same_geometry(reference, updated, tolerance=1e-9):
    problems = []
    for key in ("width", "height"):
        if reference[key] != updated[key]:
            problems.append("{}: {} != {}".format(
                key, reference[key], updated[key]))
    if abs(reference["resolution"] - updated["resolution"]) > tolerance:
        problems.append("resolution: {} != {}".format(
            reference["resolution"], updated["resolution"]))
    for index, label in enumerate(("origin.x", "origin.y", "origin.yaw")):
        if abs(reference["origin"][index] - updated["origin"][index]) > tolerance:
            problems.append("{}: {} != {}".format(
                label, reference["origin"][index], updated["origin"][index]))
    if problems:
        raise ValueError("map geometry differs; resampling is intentionally disabled:\n  "
                         + "\n  ".join(problems))


def cell_center(grid, image_column, image_row):
    # PGM rows run top-to-bottom while OccupancyGrid rows run bottom-to-top.
    cell_row = grid["height"] - 1 - image_row
    local_x = (image_column + 0.5) * grid["resolution"]
    local_y = (cell_row + 0.5) * grid["resolution"]
    origin_x, origin_y, yaw = grid["origin"]
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return (cell_row,
            origin_x + cosine * local_x - sine * local_y,
            origin_y + sine * local_x + cosine * local_y)


def unchanged_color(state):
    return ((245, 245, 245) if state == FREE else
            (128, 128, 128) if state == UNKNOWN else (35, 35, 35))


def changed_color(old_state, new_state):
    if old_state == FREE and new_state == OCCUPIED:
        return (230, 35, 35)       # obstacle addition
    if old_state == OCCUPIED and new_state == FREE:
        return (35, 105, 230)      # obstacle removal
    if new_state == UNKNOWN:
        return (180, 70, 210)      # known -> unknown
    return (245, 190, 35)          # unknown -> known


def compare(reference, updated, output_prefix):
    require_same_geometry(reference, updated)
    output_prefix = pathlib.Path(output_prefix).expanduser().resolve()
    output_prefix.parent.mkdir(parents=True, exist_ok=True)
    png_path = pathlib.Path(str(output_prefix) + ".png")
    csv_path = pathlib.Path(str(output_prefix) + ".csv")
    yaml_path = pathlib.Path(str(output_prefix) + ".yaml")

    transition_counts = {
        "{}_to_{}".format(old, new): 0
        for old in STATE_NAMES for new in STATE_NAMES
    }
    changed_rows = []
    colors = []
    width = reference["width"]
    for index, (old_state, new_state) in enumerate(zip(
            reference["states"], updated["states"])):
        transition_counts["{}_to_{}".format(
            STATE_NAMES[old_state], STATE_NAMES[new_state])] += 1
        if old_state == new_state:
            colors.append(unchanged_color(old_state))
            continue
        colors.append(changed_color(old_state, new_state))
        image_row, column = divmod(index, width)
        cell_row, world_x, world_y = cell_center(reference, column, image_row)
        changed_rows.append({
            "column": column,
            "row": cell_row,
            "world_x": "{:.6f}".format(world_x),
            "world_y": "{:.6f}".format(world_y),
            "reference_state": STATE_NAMES[old_state],
            "updated_state": STATE_NAMES[new_state],
        })

    diff_image = Image.new("RGB", (reference["width"], reference["height"]))
    diff_image.putdata(colors)
    diff_image.save(str(png_path))
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        columns = ("column", "row", "world_x", "world_y",
                   "reference_state", "updated_state")
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(changed_rows)

    added = transition_counts["free_to_occupied"]
    removed = transition_counts["occupied_to_free"]
    total_cells = reference["width"] * reference["height"]
    changed = len(changed_rows)
    occupied_intersection = sum(
        old == OCCUPIED and new == OCCUPIED
        for old, new in zip(reference["states"], updated["states"]))
    occupied_union = sum(
        old == OCCUPIED or new == OCCUPIED
        for old, new in zip(reference["states"], updated["states"]))
    cell_area = reference["resolution"] ** 2
    summary = {
        "schema_version": "1.0",
        "reference_map": str(reference["yaml_path"]),
        "updated_map": str(updated["yaml_path"]),
        "geometry": {
            "width": reference["width"],
            "height": reference["height"],
            "resolution": reference["resolution"],
            "origin": list(reference["origin"]),
        },
        "metrics": {
            "total_cells": total_cells,
            "changed_cells": changed,
            "changed_ratio": changed / total_cells if total_cells else 0.0,
            "changed_area_m2": changed * cell_area,
            "added_occupied_cells": added,
            "added_occupied_area_m2": added * cell_area,
            "removed_occupied_cells": removed,
            "removed_occupied_area_m2": removed * cell_area,
            "occupied_iou": (occupied_intersection / occupied_union
                             if occupied_union else 1.0),
        },
        "transitions": transition_counts,
        "outputs": {"difference_image": str(png_path),
                    "changed_cells_csv": str(csv_path)},
        "legend": {
            "red": "free_to_occupied",
            "blue": "occupied_to_free",
            "yellow": "unknown_to_known",
            "purple": "known_to_unknown",
            "grayscale": "unchanged",
        },
    }
    with yaml_path.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(summary, stream, sort_keys=False, allow_unicode=True)
    return summary, (png_path, csv_path, yaml_path)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Compare two ROS map_server YAML maps semantically.")
    parser.add_argument("--reference", required=True,
                        help="reference map YAML")
    parser.add_argument("--updated", required=True,
                        help="updated map YAML")
    parser.add_argument("--output", required=True,
                        help="output prefix (writes .png, .csv and .yaml)")
    return parser.parse_args()


def main():
    args = parse_args()
    try:
        reference = load_map(args.reference)
        updated = load_map(args.updated)
        summary, paths = compare(reference, updated, args.output)
    except (OSError, ValueError, yaml.YAMLError) as exception:
        print("compare_maps: error: {}".format(exception), file=sys.stderr)
        return 2
    metrics = summary["metrics"]
    print("changed={} ({:.6%}), added={}, removed={}, area={:.6f} m^2, "
          "occupied_iou={:.6f}".format(
              metrics["changed_cells"], metrics["changed_ratio"],
              metrics["added_occupied_cells"],
              metrics["removed_occupied_cells"],
              metrics["changed_area_m2"], metrics["occupied_iou"]))
    for path in paths:
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
