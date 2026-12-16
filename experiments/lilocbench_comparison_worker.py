#!/usr/bin/env python3
"""Container worker: one selected bag, manifests, native outputs and offline evaluation."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'src/lifelong_map_maintain/scripts'


def run(method, sequence, seed, batch):
    run_id = f'{batch}_{method}_{sequence}_seed{seed:04d}'
    directory = ROOT / 'experiments/results' / run_id
    config = ROOT / 'src/lifelong_map_maintain/config' / (
        {'proposed': 'default.yaml', 'stefanini': 'stefanini_original.yaml', 'csmul': 'csmul.yaml'}[method])
    launch = ROOT / 'src/lifelong_map_maintain/launch' / f'lilocbench_{method}_comparison.launch'
    bag = ROOT / 'bag' / f'{sequence}.bag'
    reference = ROOT / 'lilocbench/map/reference.yaml'
    subprocess.run([sys.executable, str(SCRIPTS / 'create_run_manifest.py'),
                    '--run-id', run_id, '--method', method, '--scenario', sequence,
                    '--seed', str(seed), '--config', str(config), '--input', str(bag),
                    '--ground-truth', str(reference), '--ground-truth', str(reference.with_suffix('.pgm')),
                    '--other', str(launch), '--other', str(launch.parent / 'lilocbench_comparison_common.launch'),
                    '--notes', 'Identical-bag repeats; frozen AMCL map; external map layers are aliases.'], check=True)
    command = ['roslaunch', 'lifelong_map_maintain', launch.name,
               f'sequence:={sequence}', f'bag_file:={bag}', f'map_file:={reference}',
               f'config:={config}', f'run_id:={run_id}', f'result_dir:={directory}',
               f'random_seed:={seed}', f'session_duration:={os.environ.get("SESSION_DURATION", "5.0")}',
               f'playback_rate:={os.environ.get("PLAYBACK_RATE", "0.25")}',
               f'odom_topic:={os.environ.get("ODOM_TOPIC", "/dingo_velocity_controller/odom")}']
    status = {'success': False, 'command': command, 'method': method, 'sequence': sequence}
    with (directory / 'roslaunch.log').open('w') as output:
        process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        def stop(signum, _frame):
            if process.poll() is None:
                os.killpg(process.pid, signum)
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        captured = False
        started = time.monotonic()
        try:
            while process.poll() is None:
                if not captured:
                    probe = subprocess.run(['rosparam', 'get', '/lilocbench_amcl'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    if probe.returncode == 0:
                        subprocess.run(['rosparam', 'dump', str(directory / 'effective_ros_params.yaml')], check=True)
                        captured = True
                if time.monotonic() - started > float(os.environ.get('RUN_TIMEOUT', '14400')):
                    raise TimeoutError('bag run exceeded wall-clock timeout')
                time.sleep(1)
            status['exit_code'] = process.returncode
            log = (directory / 'roslaunch.log').read_text(errors='replace')
            launch_errors = [line for line in log.splitlines() if 'ERROR: cannot launch node' in line]
            if launch_errors:
                raise RuntimeError('\n'.join(launch_errors))
            sessions = [json.loads(line) for line in (directory / 'session_log/sessions.jsonl').read_text().splitlines()]
            if not sessions or not captured or process.returncode:
                raise RuntimeError(f'missing sessions/parameters or roslaunch failure: sessions={len(sessions)}, parameters={captured}, exit={process.returncode}')
            # Required bag-player EOF must occur; a required-node crash can also stop roslaunch.
            log = (directory / 'roslaunch.log').read_text(errors='replace')
            if 'process has died' in log or 'process has finished cleanly' not in log:
                raise RuntimeError('launch did not finish cleanly at bag EOF; inspect roslaunch.log')
            status['sessions'] = len(sessions)
            if method in ('stefanini', 'csmul'):
                diagnostics = directory / 'processed_scan_diagnostics.jsonl'
                processed = len(diagnostics.read_text().splitlines()) if diagnostics.exists() else 0
                status['processed_scans'] = processed
                if not processed:
                    raise RuntimeError('external method processed no scans')
            missing = [str(path) for s in sessions for path in
                       [directory / 'session_log' / v for v in s['artifacts'].values()] if not path.is_file()]
            if missing:
                raise RuntimeError(f'{len(missing)} referenced map snapshots are missing')
            with (directory / 'evaluation.log').open('w') as evaluation:
                subprocess.run([sys.executable, str(SCRIPTS / 'offline_evaluator.py'),
                                '--result-dir', str(directory)], stdout=evaluation, stderr=subprocess.STDOUT, check=True)
            status['success'] = True
        except Exception as error:
            status['error'] = str(error)
            print(f'{run_id}: {error}', file=sys.stderr, flush=True)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=30)
            (directory / 'comparison_status.json').write_text(json.dumps(status, indent=2) + '\n')
    return status['success']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--method', choices=['proposed', 'stefanini', 'csmul'], required=True)
    parser.add_argument('--seed', type=int, choices=[1, 2, 3], required=True)
    parser.add_argument('--batch', required=True)
    parser.add_argument('--sequence', choices=['static_0', 'dynamics_0'], required=True)
    args = parser.parse_args()
    if not run(args.method, args.sequence, args.seed, args.batch):
        sys.exit(1)
