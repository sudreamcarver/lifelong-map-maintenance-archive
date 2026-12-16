#!/usr/bin/env python3
"""Check external-baseline artifacts without changing sensor/truth/map data."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/lifelong_map_maintain/scripts"))
from experiment_common import compatible, grid_payload_hash, read_grid


def check(directory):
    directory = Path(directory)
    errors = []
    try:
        status = json.loads((directory / "smoke_status.json").read_text())
        manifest = json.loads((directory / "baseline_manifest.json").read_text())
        truth = json.loads((directory / "ground_truth/ground_truth.json").read_text())
        reference = read_grid(directory / "ground_truth" / truth["reference_snapshot"])
        sessions = [json.loads(line) for line in
                    (directory / "session_log/sessions.jsonl").read_text().splitlines()]
        diagnostics = [json.loads(line) for line in
                       (directory / "processed_scan_diagnostics.jsonl").read_text().splitlines()]
        report = json.loads((directory / "unified_report.json").read_text())
        if not status["success"]:
            errors.append("worker did not complete successfully")
        if len(sessions) < manifest["target_sessions"]:
            errors.append("insufficient sampling windows")
        if not diagnostics:
            errors.append("algorithm never processed a scan")
        if report.get("semantic_stages_available") is not False:
            errors.append("semantic stages incorrectly enabled")
        previous_end = None
        for index, session in enumerate(sessions):
            if session["session_id"] != index:
                errors.append("non-contiguous sampling window ids")
            if session.get("sampling_only") is not True:
                errors.append("missing sampling-only declaration")
            if session.get("semantic_stages_available") is not False:
                errors.append("fabricated semantic stages")
            if session.get("cells") is not None or session.get("transitions") is not None:
                errors.append("fabricated state counts/transitions")
            if previous_end is not None and abs(session["start_time"] - previous_end) > 0.001:
                errors.append("sampling windows are not contiguous")
            if not 60 <= session["end_time"] - session["start_time"] < 60.5:
                errors.append("unexpected sampling duration")
            previous_end = session["end_time"]
            age = session["end_time"] - session["source_output_stamp"]
            if not -0.001 <= age <= 0.5:
                errors.append("stale or future external output")
            hashes = []
            for kind in ("planning", "localization", "reference"):
                grid = read_grid(directory / "session_log" / session["artifacts"][kind])
                if not compatible(reference, grid):
                    errors.append("map geometry mismatch")
                if abs(grid["stamp"] - session["end_time"]) > 0.05:
                    errors.append("snapshot sampling stamp mismatch")
                digest = grid_payload_hash(grid)
                hashes.append(digest)
                if digest != session["hashes"][kind]:
                    errors.append("snapshot hash mismatch")
            if len(set(hashes)) != 1:
                errors.append("single-layer output aliases differ")
        if sum(s["scan_count"] for s in sessions) == 0:
            errors.append("no scans in recorded windows")
        for index, diagnostic in enumerate(diagnostics, 1):
            if diagnostic["processed_scans"] != index or diagnostic["detect_ms"] < 0:
                errors.append("invalid native scan diagnostics")
        scenario = manifest["scenario"]
        events = truth["events"]
        if scenario == "S0" and events:
            errors.append("unexpected event in static scenario")
        if scenario != "S0":
            if len(events) != 1:
                errors.append("expected exactly one truth event")
            else:
                event = events[0]
                polarity = "REMOVAL" if scenario == "S4" else "ADDITION"
                if event["polarity"] != polarity:
                    errors.append("incorrect event polarity")
                if not sessions[0]["start_time"] <= event["start_time"] <= sessions[-1]["end_time"]:
                    errors.append("event outside sampling coverage")
                if scenario == "S2_D10":
                    if event["end_time"] is None:
                        errors.append("transient lifecycle has no removal time")
                    elif not 659 <= event["end_time"] - event["start_time"] <= 662:
                        errors.append("unexpected transient lifetime")
                elif event["end_time"] is not None:
                    errors.append("persistent event unexpectedly ended")
        for event in report["events"]:
            for key in ("candidate_detected", "semi_static_promoted", "reference_committed"):
                if event[key] is not None:
                    errors.append("semantic milestone must be unavailable")
        result = {"pass": not errors, "errors": sorted(set(errors)),
                  "sessions": len(sessions), "processed_scans": len(diagnostics),
                  "event_count": len(events), "parameter_profile": manifest.get("parameter_profile")}
    except (OSError, ValueError, KeyError, TypeError) as exception:
        result = {"pass": False, "errors": [str(exception)]}
    (directory / "smoke_integrity.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_dirs", nargs="+")
    args = parser.parse_args()
    outcomes = {str(directory): check(directory) for directory in args.result_dirs}
    print(json.dumps(outcomes, indent=2))
    raise SystemExit(0 if all(value["pass"] for value in outcomes.values()) else 1)
