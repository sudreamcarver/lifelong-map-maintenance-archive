#!/usr/bin/env python3
"""Run four isolated, headless external-baseline smoke tests (seed 1).

Host usage: python3 experiments/run_stefanini_four_scenario_smoke.py
The image defaults to the running ros_gui container's image. Existing result
directories and container names are rejected. No experiment data is deleted.
Sampling remains 60 s; S2-D10 keeps the original 660 s object lifetime.
S3/S4 are shortened smoke tests, not the 100-session formal experiment.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = {"S0": 10, "S2_D10": 25, "S3": 25, "S4": 25}


def manifest(destination, scenario):
    files = list((ROOT / "src/map-change-detection").rglob("*"))
    files += [ROOT / "src/lifelong_map_maintain/config" / name for name in
              ("stefanini_original.yaml", "stefanini_tb3_compatible.yaml")]
    hashes = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
              for path in files if path.is_file()}
    value = {"method_id": "stefanini_iros2022", "scenario": scenario,
             "seed": 1, "sampling_duration_s": 60, "target_sessions": SCENARIOS[scenario],
             "protocol": "smoke_only_frozen_navigation_map",
             "parameter_profile": "tb3_compatible",
             "max_trusted_angular_velocity_deg_s": 180,
             "motion_gate_adaptation": "uniform for all scenarios; upstream default 12 deg/s retained in original config",
             "source_url": "https://github.com/CentroEPiaggio/lidar_based_map_updating",
             "upstream_commit": None, "source_sha256": hashes,
             "instrumentation": "scan count and detectChanges duration only",
             "compatibility_patch": "round float32 LaserScan beam count; size downsampling from ranges length",
             "radius_parameter_key_bug": "preserved upstream behavior",
             "output_aliases": "planning/localization/reference all alias processed_map; no semantic layers"}
    (destination / "baseline_manifest.json").write_text(json.dumps(value, indent=2) + "\n")


def worker(scenario, batch):
    run_id = "{}_{}_seed0001".format(batch, scenario)
    destination = ROOT / "experiments/results" / run_id
    destination.mkdir(parents=True, exist_ok=False)
    manifest(destination, scenario)
    command = ["roslaunch", "lifelong_map_maintain", "tb3_stefanini_smoke.launch",
               "scenario:=" + scenario, "run_id:=" + run_id,
               "result_dir:=" + str(destination)]
    status = {"success": False, "target_sessions": SCENARIOS[scenario]}
    with (destination / "roslaunch.log").open("w") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        started = time.monotonic()
        try:
            while process.poll() is None:
                sessions = destination / "session_log/sessions.jsonl"
                count = len(sessions.read_text().splitlines()) if sessions.exists() else 0
                if count and not (destination / "effective_ros_params.yaml").exists():
                    subprocess.run(["rosparam", "dump",
                                    str(destination / "effective_ros_params.yaml")],
                                   stdout=log, stderr=subprocess.STDOUT, timeout=15)
                if count >= SCENARIOS[scenario]:
                    status["success"] = True
                    break
                if time.monotonic() - started > 3600:
                    status["error"] = "wall-time limit reached"
                    break
                time.sleep(2)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=40)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=20)
    if status["success"]:
        evaluation = subprocess.run([
            "python3", str(ROOT / "src/lifelong_map_maintain/scripts/offline_evaluator.py"),
            "--result-dir", str(destination)], capture_output=True, text=True)
        (destination / "evaluation.log").write_text(evaluation.stdout + evaluation.stderr)
        status["success"] = evaluation.returncode == 0
    (destination / "smoke_status.json").write_text(json.dumps(status, indent=2) + "\n")
    if status["success"]:
        integrity = subprocess.run([
            "python3", str(ROOT / "experiments/check_stefanini_smoke.py"),
            str(destination)], capture_output=True, text=True)
        (destination / "integrity_check.log").write_text(integrity.stdout + integrity.stderr)
        if integrity.returncode:
            status["success"] = False
            status["error"] = "artifact integrity check failed"
            (destination / "smoke_status.json").write_text(json.dumps(status, indent=2) + "\n")
    return 0 if status["success"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", choices=SCENARIOS)
    parser.add_argument("--batch", default="stefanini_smoke_20261002_tb3_compatible")
    parser.add_argument("--image")
    args = parser.parse_args()
    if not all(c.isalnum() or c == "_" for c in args.batch):
        parser.error("batch must contain only letters, digits and underscores")
    if args.worker:
        return worker(args.worker, args.batch)
    image = args.image or subprocess.check_output(
        ["podman", "inspect", "--format", "{{.Image}}", "ros_gui"], text=True).strip()
    # Preflight the complete batch before starting any worker.
    for scenario in SCENARIOS:
        if (ROOT / "experiments/results" / (args.batch + "_" + scenario + "_seed0001")).exists():
            raise RuntimeError("result exists: " + scenario)
        if subprocess.run(["podman", "container", "exists", args.batch + "_" + scenario]).returncode == 0:
            raise RuntimeError("container exists: " + scenario)
    for scenario in SCENARIOS:
        subprocess.run([
            "podman", "run", "-d", "--name", args.batch + "_" + scenario,
            "--network", "none", "--env", "ROS_MASTER_URI=http://localhost:11311",
            "--env", "ROS_HOSTNAME=localhost", "--env", "GAZEBO_MASTER_URI=http://localhost:11345",
            "--security-opt", "label=disable", "-v", str(ROOT) + ":/root/2D_lifelong_map_matain:rw",
            "-w", "/root/2D_lifelong_map_matain", "--entrypoint", "zsh", image, "-lc",
            "source /opt/ros/noetic/setup.zsh && source devel/setup.zsh && exec python3 "
            "experiments/run_stefanini_four_scenario_smoke.py --worker " + scenario + " --batch " + args.batch],
            check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
