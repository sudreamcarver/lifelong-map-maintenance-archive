#!/usr/bin/env python3
"""Create an immutable, checksummed experiment run directory and manifest."""

import argparse
import datetime as dt
import hashlib
import os
import pathlib
import platform
import shutil
import socket
import subprocess
import sys

import yaml


SCHEMA_VERSION = "1.0"


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def git_output(workspace, *args):
    return subprocess.check_output(
        ["git", "-C", str(workspace), *args], text=True
    ).strip()


def file_record(path, role, workspace):
    resolved = path.resolve()
    try:
        display = str(resolved.relative_to(workspace.resolve()))
    except ValueError:
        display = str(resolved)
    return {
        "role": role,
        "path": display,
        "sha256": sha256_file(resolved),
        "bytes": resolved.stat().st_size,
    }


def add_files(records, paths, role, workspace):
    for item in paths:
        path = pathlib.Path(item)
        if not path.is_file():
            raise FileNotFoundError("{} file does not exist: {}".format(role, path))
        records.append(file_record(path, role, workspace))


def parse_args():
    script = pathlib.Path(__file__).resolve()
    default_workspace = script.parents[3]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--method", required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--seed", required=True, type=int)
    parser.add_argument("--algorithm-version", default="v1.0.0")
    parser.add_argument("--build-type", default="Release")
    parser.add_argument("--config", required=True)
    parser.add_argument("--scenario-config", action="append", default=[])
    parser.add_argument("--input", action="append", default=[])
    parser.add_argument("--ground-truth", action="append", default=[])
    parser.add_argument("--other", action="append", default=[])
    parser.add_argument("--notes", default="")
    parser.add_argument("--workspace", type=pathlib.Path, default=default_workspace)
    parser.add_argument("--results-root", type=pathlib.Path)
    parser.add_argument("--overwrite", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.seed < 0:
        raise ValueError("seed must be non-negative")
    workspace = args.workspace.resolve()
    results_root = (args.results_root or workspace / "experiments/results").resolve()
    run_dir = results_root / args.run_id
    if run_dir.exists():
        if not args.overwrite:
            raise FileExistsError("run already exists: {}".format(run_dir))
        shutil.rmtree(str(run_dir))
    run_dir.mkdir(parents=True)

    status = git_output(workspace, "status", "--porcelain=v1")
    files = []
    add_files(files, [args.config], "method_config", workspace)
    add_files(files, args.scenario_config, "scenario_config", workspace)
    add_files(files, args.input, "input", workspace)
    add_files(files, args.ground_truth, "ground_truth", workspace)
    add_files(files, args.other, "other", workspace)

    manifest = {
        "schema_version": SCHEMA_VERSION,
        "run_id": args.run_id,
        "method": args.method,
        "scenario": args.scenario,
        "seed": args.seed,
        "algorithm_version": args.algorithm_version,
        "created_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "git": {
            "commit": git_output(workspace, "rev-parse", "HEAD"),
            "dirty": bool(status),
            "status_sha256": hashlib.sha256(status.encode("utf-8")).hexdigest(),
        },
        "build": {
            "type": args.build_type,
            "compiler": os.environ.get("CXX", "system-default"),
            "ros_distribution": os.environ.get("ROS_DISTRO", "unknown"),
        },
        "host": {
            "hostname": socket.gethostname(),
            "system": platform.system(),
            "release": platform.release(),
            "machine": platform.machine(),
            "python": platform.python_version(),
            "cpu_count": os.cpu_count() or 1,
        },
        "files": files,
        "notes": args.notes,
    }

    manifest_path = run_dir / "manifest.yaml"
    with manifest_path.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(manifest, stream, sort_keys=False, allow_unicode=True)
    shutil.copy2(args.config, run_dir / "method_config.yaml")
    print(str(manifest_path))


if __name__ == "__main__":
    try:
        main()
    except Exception as exception:  # CLI boundary: emit one actionable error.
        print("error: {}".format(exception), file=sys.stderr)
        sys.exit(1)
