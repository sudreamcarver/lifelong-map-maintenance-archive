#!/usr/bin/env python3
"""Create a manifest, run roslaunch, and archive effective parameters/status."""

import argparse
import datetime as dt
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

import yaml


def parse_args():
    script = pathlib.Path(__file__).resolve()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--method", required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--seed", required=True, type=int)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--scenario-config", action="append", default=[])
    parser.add_argument("--input", action="append", default=[])
    parser.add_argument("--ground-truth", action="append", default=[])
    parser.add_argument("--algorithm-version", default="v1.0.0")
    parser.add_argument("--build-type", default="Release")
    parser.add_argument("--launch-package", default="lifelong_map_maintain")
    parser.add_argument("--launch-file", default="tb3_temporal_test.launch")
    parser.add_argument("--launch-arg", action="append", default=[])
    parser.add_argument("--namespace", default="/lifelong_map_update")
    parser.add_argument("--param-timeout", type=float, default=30.0)
    parser.add_argument("--skip-offline-evaluation", action="store_true")
    parser.add_argument("--skip-integrity-check", action="store_true")
    parser.add_argument("--strict-integrity", action="store_true")
    parser.add_argument("--boundary-tolerance-cells", type=int, default=1)
    parser.add_argument("--workspace", type=pathlib.Path, default=script.parents[3])
    parser.add_argument("--results-root", type=pathlib.Path)
    return parser.parse_args()


def main():
    args = parse_args()
    workspace = args.workspace.resolve()
    results_root = (args.results_root or workspace / "experiments/results").resolve()
    run_dir = results_root / args.run_id
    scripts = pathlib.Path(__file__).resolve().parent

    # Resolve the launch file before creating an immutable run. This catches an
    # unsourced/stale catkin environment without leaving an unusable manifest.
    try:
        package_path = pathlib.Path(
            subprocess.check_output(
                ["rospack", "find", args.launch_package], text=True
            ).strip()
        ).resolve()
    except (FileNotFoundError, subprocess.CalledProcessError) as exception:
        raise RuntimeError(
            "ROS cannot find package '{}'; source {}/devel/setup.zsh "
            "(or setup.bash) first".format(args.launch_package, workspace)
        ) from exception
    launch_path = package_path / "launch" / args.launch_file
    if not launch_path.is_file():
        expected = workspace / "src" / args.launch_package / "launch" / args.launch_file
        raise RuntimeError(
            "rospack resolves '{}' to '{}', but '{}' is missing. Expected this "
            "workspace package at '{}'. Rebuild, source {}/devel/setup.zsh, and "
            "run 'rospack profile'".format(
                args.launch_package, package_path, launch_path, expected.parent.parent,
                workspace,
            )
        )

    subprocess.check_call([
        sys.executable, str(scripts / "validate_algorithm_config.py"),
        str(args.config),
    ])
    manifest_command = [
        sys.executable, str(scripts / "create_run_manifest.py"),
        "--run-id", args.run_id, "--method", args.method,
        "--scenario", args.scenario, "--seed", str(args.seed),
        "--config", str(args.config), "--algorithm-version", args.algorithm_version,
        "--build-type", args.build_type, "--workspace", str(workspace),
        "--results-root", str(results_root),
    ]
    for value in args.scenario_config:
        manifest_command += ["--scenario-config", value]
    for value in args.input:
        manifest_command += ["--input", value]
    for value in args.ground_truth:
        manifest_command += ["--ground-truth", value]
    subprocess.check_call(manifest_command)

    launch_command = [
        "roslaunch", str(launch_path),
        "config:={}".format(args.config.resolve()),
        "run_id:={}".format(args.run_id),
        "scenario_id:={}".format(args.scenario),
        "method_id:={}".format(args.method),
        "random_seed:={}".format(args.seed),
        "result_dir:={}".format(run_dir),
    ] + args.launch_arg
    process = subprocess.Popen(launch_command, cwd=str(workspace))

    def forward_signal(signum, _frame):
        if process.poll() is None:
            process.send_signal(signum)

    signal.signal(signal.SIGINT, forward_signal)
    signal.signal(signal.SIGTERM, forward_signal)
    params_captured = False
    deadline = time.monotonic() + args.param_timeout
    while process.poll() is None and time.monotonic() < deadline:
        probe = subprocess.run(
            ["rosparam", "get", args.namespace + "/run_id"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        if probe.returncode == 0:
            subprocess.check_call([
                sys.executable, str(scripts / "capture_effective_params.py"),
                "--run-dir", str(run_dir), "--namespace", args.namespace,
            ])
            params_captured = True
            break
        time.sleep(0.5)

    exit_code = process.wait()
    offline_evaluation = {
        "attempted": False,
        "success": False,
        "report": None,
    }
    truth_path = run_dir / "ground_truth/ground_truth.json"
    session_path = run_dir / "session_log/sessions.jsonl"
    if (not args.skip_offline_evaluation
            and truth_path.is_file() and session_path.is_file()
            and session_path.stat().st_size > 0):
        offline_evaluation["attempted"] = True
        evaluator_command = [
            sys.executable, str(scripts / "offline_evaluator.py"),
            "--result-dir", str(run_dir),
            "--boundary-tolerance-cells",
            str(max(0, args.boundary_tolerance_cells)),
        ]
        evaluation = subprocess.run(evaluator_command)
        offline_evaluation["success"] = evaluation.returncode == 0
        if evaluation.returncode == 0:
            offline_evaluation["report"] = "unified_report.json"

    status = {
        "schema_version": "1.0",
        "run_id": args.run_id,
        "ended_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "exit_code": exit_code,
        "effective_params_captured": params_captured,
        "launch_command": launch_command,
        "offline_evaluation": offline_evaluation,
    }
    status_path = run_dir / "run_status.yaml"
    with status_path.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(status, stream, sort_keys=False, allow_unicode=True)

    integrity = {
        "attempted": False,
        "success": False,
        "report": None,
        "status": None,
    }
    integrity_code = 0
    if not args.skip_integrity_check:
        integrity["attempted"] = True
        integrity_command = [
            sys.executable, str(scripts / "validate_run_artifacts.py"),
            "--run-dir", str(run_dir),
            "--workspace", str(workspace),
        ]
        if args.strict_integrity:
            integrity_command.append("--strict")
        validation = subprocess.run(integrity_command)
        integrity_code = validation.returncode
        integrity["success"] = integrity_code == 0
        integrity_report = run_dir / "integrity_report.json"
        if integrity_report.is_file():
            integrity["report"] = integrity_report.name
            try:
                integrity["status"] = json.loads(
                    integrity_report.read_text(encoding="utf-8")
                ).get("status")
            except (OSError, ValueError):
                pass
    status["integrity_check"] = integrity
    temporary_status = status_path.with_suffix(".yaml.tmp")
    with temporary_status.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(status, stream, sort_keys=False, allow_unicode=True)
    os.replace(str(temporary_status), str(status_path))
    return exit_code if exit_code else integrity_code


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exception:
        print("error: {}".format(exception), file=sys.stderr)
        sys.exit(1)
