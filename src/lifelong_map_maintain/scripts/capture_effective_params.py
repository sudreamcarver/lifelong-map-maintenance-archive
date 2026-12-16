#!/usr/bin/env python3
"""Capture the effective private ROS parameters after launch."""

import argparse
import hashlib
import pathlib
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=pathlib.Path)
    parser.add_argument("--namespace", default="/lifelong_map_update")
    args = parser.parse_args()
    if not args.run_dir.is_dir():
        raise FileNotFoundError("run directory does not exist: {}".format(args.run_dir))
    content = subprocess.check_output(
        ["rosparam", "get", args.namespace], stderr=subprocess.STDOUT
    )
    output = args.run_dir / "effective_ros_params.yaml"
    output.write_bytes(content)
    digest = hashlib.sha256(content).hexdigest()
    (args.run_dir / "effective_ros_params.sha256").write_text(
        "{}  {}\n".format(digest, output.name), encoding="utf-8"
    )
    print("{} {}".format(output, digest))


if __name__ == "__main__":
    try:
        main()
    except Exception as exception:
        print("error: {}".format(exception), file=sys.stderr)
        sys.exit(1)
