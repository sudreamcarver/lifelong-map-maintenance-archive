#!/usr/bin/env python3
"""Validate that an experiment YAML contains every frozen v1 core parameter."""

import argparse
import pathlib
import sys

import yaml


REQUIRED = {
    "config_schema_version", "run_id", "scenario_id", "method_id",
    "random_seed", "algorithm_version", "map_topic", "scan_topic",
    "map_frame", "session_duration", "registration_quality",
    "map_output_prefix", "auto_save_map_versions",
    "pose_quality_min", "accept_quality_min", "quarantine_quality_min",
    "relocalize_translation", "relocalize_rotation", "hit_weight",
    "free_weight", "hit_endpoint_clearance", "boundary_uncertainty_radius",
    "boundary_evidence_weight", "visibility_weight", "u_min", "u0",
    "h_min_direct",
    "f_min_direct", "h_conflict", "f_conflict", "rho_conflict", "rho_occ",
    "rho_free", "scale_taus", "alpha0", "beta0", "kappa0", "p_init_occ",
    "p_init_free", "theta_occ", "theta_free", "dwell_gap_max",
    "tau_consecutive_conflict", "p_add", "p_remove", "c_min", "area_min",
    "consistency_min", "current_spatial_conflict_max", "tau_iou",
    "tau_valid_episode_fraction", "tau_cell_coverage",
    "tau_cell_episode_support", "revisit_min_gap", "tau_distinct_visits",
    "tau_visible_time", "tau_revisit_consistency",
    "contradictory_visit_min_gap", "tau_contradictory_visits",
    "candidate_stale_timeout", "tau_baseline_consecutive",
    "tau_baseline_total", "tau_baseline_region_fraction", "tau_coverage",
    "tau_support", "tau_sessions", "tau_semi_span", "tau_static_span",
    "tau_switch_rate", "tau_max_gap", "theta_long_confidence",
    "theta_fresh", "tau_spatial", "tau_promotion",
    "stable_additional_decisions", "stable_removal_decisions",
    "ordinary_decisions", "theta_plan_occ", "theta_plan_free",
    "localization_candidate_weight",
}


def in_unit_interval(config, names):
    for name in names:
        value = config[name]
        if not isinstance(value, (int, float)) or not 0.0 <= value <= 1.0:
            raise ValueError("{} must be in [0,1]".format(name))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=pathlib.Path)
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("top-level YAML value must be a mapping")
    missing = sorted(REQUIRED - set(config))
    if missing:
        raise ValueError("missing parameters: {}".format(", ".join(missing)))
    if str(config["config_schema_version"]) != "1.0":
        raise ValueError("unsupported config_schema_version")
    taus = config["scale_taus"]
    if not isinstance(taus, list) or not taus or any(value <= 0 for value in taus):
        raise ValueError("scale_taus must be a non-empty list of positive values")
    if list(taus) != sorted(taus):
        raise ValueError("scale_taus must be ordered from short to long")
    in_unit_interval(config, {
        "pose_quality_min", "accept_quality_min", "quarantine_quality_min",
        "rho_conflict", "rho_occ", "rho_free", "p_init_occ", "p_init_free",
        "theta_occ", "theta_free", "p_add", "p_remove", "c_min",
        "consistency_min", "current_spatial_conflict_max", "tau_iou",
        "tau_valid_episode_fraction", "tau_baseline_region_fraction",
        "tau_coverage", "tau_support", "tau_switch_rate",
        "tau_revisit_consistency",
        "theta_long_confidence", "tau_spatial", "tau_promotion",
        "theta_plan_occ", "theta_plan_free", "localization_candidate_weight",
        "boundary_evidence_weight",
    })
    if not config["rho_free"] < config["rho_occ"]:
        raise ValueError("rho_free must be lower than rho_occ")
    if not config["theta_free"] < config["theta_occ"]:
        raise ValueError("theta_free must be lower than theta_occ")
    if not config["p_remove"] < config["p_add"]:
        raise ValueError("p_remove must be lower than p_add")
    if config["hit_endpoint_clearance"] < 0:
        raise ValueError("hit_endpoint_clearance must be non-negative")
    if config["boundary_uncertainty_radius"] < 0:
        raise ValueError("boundary_uncertainty_radius must be non-negative")
    for name in {
            "revisit_min_gap", "tau_visible_time",
            "contradictory_visit_min_gap", "candidate_stale_timeout"}:
        if config[name] < 0:
            raise ValueError("{} must be non-negative".format(name))
    print("valid: {} parameters, schema 1.0".format(len(REQUIRED)))


if __name__ == "__main__":
    try:
        main()
    except Exception as exception:
        print("error: {}".format(exception), file=sys.stderr)
        sys.exit(1)
