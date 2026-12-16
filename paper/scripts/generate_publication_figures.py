#!/usr/bin/env python3
"""Generate all manuscript figures from archived experiment artifacts.

Outputs are written to paper/figures as 300 dpi PNG and vector PDF files.
The script is read-only with respect to experiments/results and paper_data.
"""

from __future__ import annotations

import csv
import gzip
import json
import math
from collections import defaultdict
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib import patches
from matplotlib.colors import LogNorm
from PIL import Image


ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / "experiments" / "results"
BUNDLE = ROOT / "paper_data" / "2026-09-15_experiment_data_bundle"
OUT = ROOT / "paper" / "figures"

BLUE = "#0072B2"
ORANGE = "#E69F00"
GREEN = "#009E73"
RED = "#D55E00"
PURPLE = "#7E57C2"
SKY = "#56B4E9"
GRAY = "#6B7280"
DARK = "#1F2937"
LIGHT = "#F3F4F6"


def setup_style() -> None:
    mpl.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 8.5,
            "axes.titlesize": 9.5,
            "axes.labelsize": 8.5,
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "legend.fontsize": 7.5,
            "axes.linewidth": 0.7,
            "lines.linewidth": 1.6,
            "figure.dpi": 120,
            "savefig.dpi": 300,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )


def save(fig: plt.Figure, stem: str) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / f"{stem}.png", bbox_inches="tight", facecolor="white")
    fig.savefig(OUT / f"{stem}.pdf", bbox_inches="tight", facecolor="white")
    plt.close(fig)


def box(ax, xy, width, height, text, fc, ec=DARK, fontsize=8.2, lw=1.0):
    item = patches.FancyBboxPatch(
        xy,
        width,
        height,
        boxstyle="round,pad=0.018,rounding_size=0.025",
        facecolor=fc,
        edgecolor=ec,
        linewidth=lw,
    )
    ax.add_patch(item)
    ax.text(
        xy[0] + width / 2,
        xy[1] + height / 2,
        text,
        ha="center",
        va="center",
        fontsize=fontsize,
        color=DARK,
    )
    return item


def arrow(ax, start, end, color=GRAY, lw=1.25, connectionstyle="arc3"):
    ax.annotate(
        "",
        xy=end,
        xytext=start,
        arrowprops=dict(
            arrowstyle="-|>",
            color=color,
            lw=lw,
            shrinkA=2,
            shrinkB=2,
            connectionstyle=connectionstyle,
        ),
    )


def panel_label(ax, label: str) -> None:
    ax.text(
        -0.08,
        1.05,
        label,
        transform=ax.transAxes,
        fontsize=10,
        fontweight="bold",
        va="top",
    )


def read_json(path: Path):
    return json.loads(path.read_text())


def read_sessions(run_id: str):
    path = RESULTS / run_id / "session_log" / "sessions.jsonl"
    return [json.loads(line) for line in path.open() if line.strip()]


def selected_runs():
    with (BUNDLE / "tables" / "run_metrics.csv").open() as handle:
        return list(csv.DictReader(handle))


def group_summary():
    with (BUNDLE / "tables" / "group_summary.csv").open() as handle:
        return {row["group"]: row for row in csv.DictReader(handle)}


def figure_01_system_overview() -> None:
    fig, ax = plt.subplots(figsize=(7.45, 4.15))
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")

    ax.text(0.02, 0.95, "Observation and evidence", weight="bold", color=BLUE, fontsize=9.3)
    ax.text(0.38, 0.95, "Temporal-spatial decision", weight="bold", color=GREEN, fontsize=9.3)
    ax.text(0.76, 0.95, "Publication and history", weight="bold", color=RED, fontsize=9.3)

    box(ax, (0.02, 0.69), 0.13, 0.13, "Localized\n2D lidar scans", "#E8F4FA")
    box(ax, (0.19, 0.69), 0.13, 0.13, "Session quality\ngate", "#E8F4FA")
    box(ax, (0.10, 0.42), 0.14, 0.16, "Visibility-aware\nevidence\n$h_i, f_i, u_i, \\rho_i$", "#E8F4FA")
    arrow(ax, (0.15, 0.755), (0.19, 0.755))
    arrow(ax, (0.255, 0.69), (0.19, 0.58))

    box(ax, (0.37, 0.69), 0.17, 0.13, "Multi-scale cell memory\n$\\tau_s, \\tau_m, \\tau_l$", "#E9F6F1")
    box(ax, (0.37, 0.42), 0.17, 0.16, "Episode statistics\nvisits, dwell, conflict,\nbaseline recovery", "#E9F6F1")
    box(ax, (0.59, 0.55), 0.14, 0.16, "Connected regions\n+ spatial score\n+ commit mask", "#E9F6F1")
    box(ax, (0.48, 0.17), 0.16, 0.14, "Bidirectional\nhysteretic FSM", "#FFF3DD")
    arrow(ax, (0.24, 0.50), (0.37, 0.50))
    arrow(ax, (0.455, 0.69), (0.455, 0.58))
    arrow(ax, (0.54, 0.50), (0.59, 0.63))
    arrow(ax, (0.66, 0.55), (0.59, 0.31))

    box(ax, (0.77, 0.71), 0.19, 0.12, "Localization map\ncommitted reference", "#FDECEA")
    box(ax, (0.77, 0.50), 0.19, 0.12, "Planning map\n+ semi-static changes", "#FDECEA")
    box(ax, (0.77, 0.29), 0.19, 0.12, "Reference map\n+ semantic delta", "#FDECEA")
    box(ax, (0.77, 0.08), 0.19, 0.12, "Atomic versions\ncheckout / restore", "#FDECEA")
    arrow(ax, (0.64, 0.24), (0.77, 0.56), connectionstyle="arc3,rad=-0.10")
    arrow(ax, (0.64, 0.24), (0.77, 0.77), connectionstyle="arc3,rad=-0.18")
    arrow(ax, (0.64, 0.24), (0.77, 0.35), connectionstyle="arc3,rad=0.05")
    arrow(ax, (0.865, 0.29), (0.865, 0.20))

    ax.text(
        0.02,
        0.11,
        "Only ACCEPT sessions update memory; missing visibility is not negative evidence.",
        fontsize=7.0,
        color=GRAY,
        va="bottom",
    )
    save(fig, "fig01_system_overview")


def figure_02_temporal_memory_and_fsm() -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.45, 3.35), gridspec_kw={"width_ratios": [1.0, 1.25]})

    t = np.linspace(0, 10, 300)
    for tau, color, label in [(1.5, ORANGE, "short"), (4.0, BLUE, "mid"), (9.0, GREEN, "long")]:
        ax1.plot(t, np.exp(-t / tau), color=color, label=f"{label}: $\\tau={tau:g}$")
    ax1.axvspan(3.1, 5.2, color="#E5E7EB", alpha=0.8)
    ax1.text(4.15, 0.88, "unvisited / occluded", ha="center", color=GRAY, fontsize=7.5)
    ax1.text(4.15, 0.78, "$\\bar p$ frozen; confidence decays", ha="center", color=GRAY, fontsize=7.2)
    ax1.scatter([0, 3.1, 5.2, 8.2], [1.0, 0.53, 0.41, 0.29], s=18, color=DARK, zorder=4)
    ax1.set(xlabel="Elapsed time after evidence", ylabel="Effective confidence", ylim=(0, 1.05), xlim=(0, 10))
    ax1.legend(frameon=False, loc="upper right")
    ax1.grid(axis="y", color="#E5E7EB", lw=0.7)
    ax1.set_title("Multi-scale evidence freshness")
    panel_label(ax1, "(a)")

    ax2.set_xlim(0, 1)
    ax2.set_ylim(0, 1)
    ax2.axis("off")
    y_add, y_rem = 0.69, 0.27
    xs = [0.02, 0.27, 0.55, 0.82]
    widths = [0.17, 0.20, 0.20, 0.16]
    add_labels = ["STABLE\nFREE", "ADD\nCANDIDATE", "SEMI-STATIC\nOCCUPIED", "STABLE\nOCCUPIED"]
    rem_labels = ["STABLE\nOCCUPIED", "REMOVE\nCANDIDATE", "SEMI-STATIC\nFREE", "STABLE\nFREE"]
    colors = ["#E8F4FA", "#FFF3DD", "#E9F6F1", "#FDECEA"]
    for y, labels in [(y_add, add_labels), (y_rem, rem_labels)]:
        for x, w, label, color in zip(xs, widths, labels, colors):
            box(ax2, (x, y), w, 0.16, label, color, fontsize=7.2)
        for i in range(3):
            arrow(ax2, (xs[i] + widths[i], y + 0.10), (xs[i + 1], y + 0.10), color=GREEN)
            arrow(ax2, (xs[i + 1], y + 0.055), (xs[i] + widths[i], y + 0.055), color=RED)
    ax2.text(0.02, 0.90, "Addition path", color=BLUE, weight="bold")
    ax2.text(0.02, 0.48, "Removal path", color=PURPLE, weight="bold")
    ax2.text(
        0.50,
        0.04,
        "Advance: time span + distinct visits + coverage + spatial consistency\n"
        "Recover: explicit evidence supporting the current reference state",
        ha="center",
        va="bottom",
        fontsize=7.3,
        color=GRAY,
    )
    ax2.set_title("Reversible publication states")
    panel_label(ax2, "(b)")
    fig.subplots_adjust(wspace=0.28)
    save(fig, "fig02_temporal_memory_and_fsm")


def load_map(yaml_path: Path):
    meta = yaml.safe_load(yaml_path.read_text())
    image = np.asarray(Image.open(yaml_path.parent / meta["image"]).convert("L"))
    ox, oy, _ = meta["origin"]
    resolution = float(meta["resolution"])
    extent = [ox, ox + image.shape[1] * resolution, oy, oy + image.shape[0] * resolution]
    return image, extent


def figure_03_experimental_design() -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.45, 3.35), gridspec_kw={"width_ratios": [1.1, 1.0]})
    image, extent = load_map(ROOT / "src/lifelong_map_maintain/maps/temporal_benchmark/reference.yaml")
    ax1.imshow(image, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
    patrol = yaml.safe_load((ROOT / "src/lifelong_map_maintain/config/formal_patrol.yaml").read_text())["waypoints"]
    px = [p["x"] for p in patrol] + [patrol[0]["x"]]
    py = [p["y"] for p in patrol] + [patrol[0]["y"]]
    ax1.plot(px, py, "-o", color=BLUE, ms=3.5, lw=1.4, label="whole-map patrol")
    ax1.add_patch(patches.Rectangle((-2.25, -1.25), 0.5, 0.5, fc=RED, ec="white", lw=0.8, label="added box"))
    ax1.add_patch(patches.Circle((1.78393, -1.24038), 0.5, fc=PURPLE, ec="white", lw=0.8, label="removed cylinder"))
    for index, point in enumerate(patrol, 1):
        ax1.text(point["x"] + 0.12, point["y"] + 0.10, str(index), color=BLUE, weight="bold", fontsize=7)
    ax1.set(xlabel="$x$ (m)", ylabel="$y$ (m)", xlim=(-5.4, 4.7), ylim=(-4.6, 4.3))
    ax1.set_title("Controlled Gazebo map and patrol")
    ax1.legend(frameon=True, framealpha=0.9, fontsize=6.8, loc="lower left")
    panel_label(ax1, "(a)")

    ax2.axis("off")
    ax2.set_xlim(0, 1)
    ax2.set_ylim(0, 1)
    rows = [
        ("Controlled", "S0", "static reference", GRAY),
        ("Controlled", "S2", "box: 1 / 3 / 10 / 50 sessions", ORANGE),
        ("Controlled", "S3", "persistent addition", RED),
        ("Controlled", "S4", "persistent removal", PURPLE),
        ("LILocBench", "static_0", "nominally static", GRAY),
        ("LILocBench", "dynamics_0", "short-term dynamics", ORANGE),
        ("LILocBench", "lt_changes_0", "long-term change", RED),
        ("LILocBench", "lt_changes_\ndynamics_0", "combined change", PURPLE),
    ]
    table = ax2.table(
        cellText=[[source, code, desc] for source, code, desc, _ in rows],
        colLabels=["Source", "Scenario", "Condition"],
        cellLoc="left",
        colLoc="left",
        colWidths=[0.23, 0.34, 0.43],
        bbox=[0.01, 0.16, 0.98, 0.74],
    )
    table.auto_set_font_size(False)
    table.set_fontsize(6.8)
    for (row, col), cell in table.get_celld().items():
        cell.set_edgecolor("#D1D5DB")
        cell.set_linewidth(0.45)
        cell.PAD = 0.08
        if row == 0:
            cell.set_facecolor("#E5E7EB")
            cell.set_text_props(weight="bold", color=DARK)
        else:
            cell.set_facecolor("#F8FAFC" if rows[row - 1][0] == "Controlled" else "#FFF7ED")
            if col == 1:
                cell.set_text_props(weight="bold")
    ax2.text(
        0.02,
        0.055,
        "Three formal repeats per row/profile. LILocBench repeats replay identical bags.\n"
        "Conservative and Compressed-Time profiles are evaluated separately.",
        fontsize=6.7,
        color=GRAY,
    )
    ax2.set_title("Scenarios used in the manuscript")
    panel_label(ax2, "(b)")
    fig.subplots_adjust(wspace=0.18)
    save(fig, "fig03_experimental_design")


def float_field(row, name):
    value = row.get(name, "")
    return float(value) if value not in (None, "") else math.nan


def figure_04_controlled_duration_response() -> None:
    rows = selected_runs()
    groups = ["sim_transient_D01", "sim_transient_D03", "sim_transient_D10", "sim_transient_D50", "sim_permanent_addition"]
    labels = ["1", "3", "10", "50", "Persistent\n(whole run)"]
    planning, effective = [], []
    planning_err, effective_err = [], []
    for group in groups:
        subset = [r for r in rows if r["group"] == group]
        p = np.array([float_field(r, "sessions_with_planning_changes") for r in subset])
        e = np.array([float_field(r, "max_effective_false_addition_cells") for r in subset])
        planning.append(p.mean())
        planning_err.append(p.std())
        effective.append(e.mean())
        effective_err.append(e.std())

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.45, 3.05))
    x = np.arange(len(groups))
    ax1.bar(x, planning, yerr=planning_err, color=[SKY, SKY, SKY, ORANGE, RED], edgecolor="white", capsize=2.5)
    ax1.set_xticks(x, labels)
    ax1.set(ylabel="Sessions with planning changes", xlabel="Obstacle duration (complete sessions)")
    ax1.set_title("Temporal response of the planning layer")
    ax1.grid(axis="y", color="#E5E7EB", lw=0.7)
    panel_label(ax1, "(a)")

    ax2.bar(x, effective, yerr=effective_err, color=[SKY, SKY, SKY, ORANGE, RED], edgecolor="white", capsize=2.5)
    ax2.set_xticks(x, labels)
    ax2.set(ylabel="Maximum effective changed cells", xlabel="Obstacle duration (complete sessions)")
    ax2.set_title("Peak spatial response outside wall tolerance")
    ax2.grid(axis="y", color="#E5E7EB", lw=0.7)
    panel_label(ax2, "(b)")
    fig.subplots_adjust(wspace=0.27, bottom=0.22)
    save(fig, "fig04_controlled_duration_response")


def aligned_state_series(run_ids, cell_key, event_key=0):
    series = []
    event_times = []
    reports = []
    for run_id in run_ids:
        report = read_json(BUNDLE / "run_records" / run_id / "unified_report.json")
        event = report["events"][event_key]
        rows = read_sessions(run_id)
        t0 = event["start_time"]
        times = np.array([r["end_time"] - t0 for r in rows])
        values = np.array([r["cells"][cell_key] for r in rows], dtype=float)
        series.append((times, values))
        event_times.append(t0)
        reports.append(event)
    return series, reports


def interpolate_runs(series, points=240):
    lo = max(s[0][0] for s in series)
    hi = min(s[0][-1] for s in series)
    grid = np.linspace(lo, hi, points)
    values = np.vstack([np.interp(grid, t, v) for t, v in series])
    return grid, values


def figure_05_controlled_lifecycle() -> None:
    fig, axes = plt.subplots(1, 2, figsize=(7.45, 3.15), sharey=False)
    specs = [
        ("formal_v1a_S03_P_seed", "add_candidate", "semi_static_occupied", "Persistent addition", ORANGE, RED),
        ("formal_v1a_S04_P_seed", "remove_candidate", "semi_static_free", "Persistent removal", PURPLE, GREEN),
    ]
    for index, (prefix, candidate_key, semi_key, title, c1, c2) in enumerate(specs):
        run_ids = [f"{prefix}{seed:04d}" for seed in (1, 2, 3)]
        cand_series, reports = aligned_state_series(run_ids, candidate_key)
        semi_series, _ = aligned_state_series(run_ids, semi_key)
        t, cand = interpolate_runs(cand_series)
        _, semi = interpolate_runs(semi_series)
        ax = axes[index]
        for values, color, label in [(cand, c1, "candidate cells"), (semi, c2, "semi-static cells")]:
            ax.fill_between(t, values.min(axis=0), values.max(axis=0), color=color, alpha=0.16, lw=0)
            ax.plot(t, values.mean(axis=0), color=color, label=label)
        candidate_latency = np.mean([e["candidate_detection_latency_s"] for e in reports])
        planning_latency = np.mean([e["planning_promotion_latency_s"] for e in reports])
        ax.axvline(0, color=DARK, ls="--", lw=1.0, label="world change")
        ax.axvline(candidate_latency, color=c1, ls=":", lw=1.2)
        ax.axvline(planning_latency, color=c2, ls=":", lw=1.2)
        ax.text(candidate_latency, 0.98, "C", transform=ax.get_xaxis_transform(), va="top", ha="right", fontsize=7.0, weight="bold", color=c1, bbox=dict(fc="white", ec="none", pad=0.4))
        ax.text(planning_latency, 0.98, "P", transform=ax.get_xaxis_transform(), va="top", ha="right", fontsize=7.0, weight="bold", color=c2, bbox=dict(fc="white", ec="none", pad=0.4))
        ax.set(xlabel="Time from ground-truth event (s)", ylabel="Cells in publication state", title=title)
        ax.grid(axis="y", color="#E5E7EB", lw=0.7)
        ax.legend(frameon=False, loc="lower left")
        panel_label(ax, f"({chr(97 + index)})")
    fig.subplots_adjust(wspace=0.26, bottom=0.18)
    save(fig, "fig05_controlled_lifecycle")


def figure_06_profile_comparison() -> None:
    summary = group_summary()
    sequences = ["Static", "Long-term", "Long-term +\ndynamic"]
    conservative_groups = [
        "lilocbench_static0_conservative",
        "lilocbench_lt_changes0_conservative",
        "lilocbench_lt_changes_dynamics0_conservative",
    ]
    compressed_groups = [
        "lilocbench_static0_compressed_time",
        "lilocbench_lt_changes0_compressed_time",
        "lilocbench_lt_changes_dynamics0_compressed_time",
    ]
    metrics = [
        ("final_map_version_mean", "Final reference-map version"),
        ("sessions_with_planning_changes_mean", "Sessions with planning changes"),
    ]
    fig, axes = plt.subplots(1, 2, figsize=(7.45, 3.1))
    x = np.arange(3)
    width = 0.35
    for index, (metric, ylabel) in enumerate(metrics):
        ax = axes[index]
        cons = [float(summary[g][metric]) for g in conservative_groups]
        comp = [float(summary[g][metric]) for g in compressed_groups]
        ax.bar(x - width / 2, cons, width, color=BLUE, label="Conservative")
        ax.bar(x + width / 2, comp, width, color=RED, label="Compressed-Time")
        ax.set_xticks(x, sequences)
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", color="#E5E7EB", lw=0.7)
        ax.legend(frameon=False)
        panel_label(ax, f"({chr(97 + index)})")
    axes[0].set_title("Stable reference adaptation")
    axes[1].set_title("Planning-layer adaptation")
    fig.subplots_adjust(wspace=0.25, bottom=0.21)
    save(fig, "fig06_lilocbench_profile_comparison")


def load_snapshot(run_id: str, session_id: int, layer: str):
    path = RESULTS / run_id / "session_log" / "snapshots" / f"session_{session_id:06d}_{layer}.json.gz"
    with gzip.open(path, "rt") as handle:
        record = json.load(handle)
    data = np.asarray(record["data"], dtype=np.int16).reshape(record["height"], record["width"])
    return record, data


def figure_05b_controlled_map_outputs() -> None:
    fig, axes = plt.subplots(1, 2, figsize=(7.45, 3.25))
    specs = [
        ("formal_v1a_S03_P_seed0001", "Persistent addition", "addition"),
        ("formal_v1a_S04_P_seed0001", "Persistent removal", "removal"),
    ]
    legend_handles = [
        patches.Patch(fc=RED, label="new planning obstacle"),
        patches.Patch(fc=BLUE, label="planning-space removal"),
        patches.Patch(fc="none", ec=GREEN, lw=1.4, label="ground-truth footprint"),
    ]
    for index, (run_id, title, polarity) in enumerate(specs):
        ref_record, reference = load_snapshot(run_id, 103, "reference")
        _, planning = load_snapshot(run_id, 103, "planning")
        base = np.where(reference < 0, 0.62, np.where(reference >= 50, 0.12, 0.98))
        base = np.flipud(base)
        addition = np.flipud((reference == 0) & (planning >= 50))
        removal = np.flipud((reference >= 50) & (planning == 0))
        ox, oy, _ = ref_record["origin"]
        resolution = ref_record["resolution"]
        extent = [ox, ox + ref_record["width"] * resolution, oy, oy + ref_record["height"] * resolution]
        ax = axes[index]
        ax.imshow(base, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=1)
        add_overlay = np.ma.masked_where(~addition, addition)
        remove_overlay = np.ma.masked_where(~removal, removal)
        ax.imshow(add_overlay, cmap=mpl.colors.ListedColormap([RED]), origin="upper", extent=extent, vmin=0, vmax=1, interpolation="nearest")
        ax.imshow(remove_overlay, cmap=mpl.colors.ListedColormap([BLUE]), origin="upper", extent=extent, vmin=0, vmax=1, interpolation="nearest")
        if polarity == "addition":
            ax.add_patch(patches.Rectangle((-2.25, -1.25), 0.5, 0.5, fc="none", ec=GREEN, lw=1.4))
        else:
            ax.add_patch(patches.Circle((1.78393, -1.24038), 0.5, fc="none", ec=GREEN, lw=1.4))
        ax.set(xlim=(-3.2, 3.1), ylim=(-2.8, 0.3), xlabel="$x$ (m)", ylabel="$y$ (m)", title=title)
        ax.set_aspect("equal")
        panel_label(ax, f"({chr(97 + index)})")
    fig.legend(handles=legend_handles, loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, -0.01))
    fig.subplots_adjust(wspace=0.22, bottom=0.23)
    save(fig, "fig05b_controlled_map_outputs")


def map_base_and_crop():
    base = np.asarray(Image.open(ROOT / "lilocbench/map/reference.pgm").convert("L"))
    known = base != 205
    ys, xs = np.where(known)
    pad = 22
    crop = (
        max(0, ys.min() - pad),
        min(base.shape[0], ys.max() + pad + 1),
        max(0, xs.min() - pad),
        min(base.shape[1], xs.max() + pad + 1),
    )
    return base, crop


def transition_counts(run_ids, reference_only=False):
    base, _ = map_base_and_crop()
    counts = np.zeros(base.shape, dtype=float)
    for run_id in run_ids:
        path = RESULTS / run_id / "session_log" / "algorithm_deltas.jsonl"
        for line in path.open():
            delta = json.loads(line)
            for entry in delta["entries"]:
                if reference_only and entry["old_reference_state"] == entry["new_reference_state"]:
                    continue
                cell_id = int(entry["cell_id"])
                y, x = divmod(cell_id, base.shape[1])
                counts[base.shape[0] - 1 - y, x] += 1
    return counts


def overlay_heatmap(ax, counts, title, vmax):
    base, crop = map_base_and_crop()
    y0, y1, x0, x1 = crop
    display = np.where(base < 65, 0.12, np.where(base > 240, 0.98, 0.63))
    ax.imshow(display[y0:y1, x0:x1], cmap="gray", origin="upper", vmin=0, vmax=1)
    masked = np.ma.masked_less_equal(counts[y0:y1, x0:x1], 0)
    ax.imshow(masked, cmap="inferno", origin="upper", norm=LogNorm(vmin=1, vmax=vmax), alpha=0.92)
    ax.set_title(title)
    ax.set_xticks([])
    ax.set_yticks([])
    scale_pixels = int(round(10.0 / 0.05))
    x_end = (x1 - x0) - 24
    x_start = x_end - scale_pixels
    y_bar = (y1 - y0) - 25
    ax.plot([x_start, x_end], [y_bar, y_bar], color=DARK, lw=2.2, solid_capstyle="butt")
    ax.text((x_start + x_end) / 2, y_bar - 10, "10 m", ha="center", va="bottom", fontsize=6.5, color=DARK)
    for spine in ax.spines.values():
        spine.set_color("#D1D5DB")


def figure_07_spatial_heatmaps() -> None:
    static_runs = [f"lilocbench_static0_compressed_time_P_seed{seed:04d}" for seed in (1, 2, 3)]
    cons_runs = [f"lilocbench_lt_changes_dynamics0_conservative_P_seed{seed:04d}" for seed in (1, 2, 3)]
    comp_runs = [f"lilocbench_lt_changes_dynamics0_compressed_time_P_seed{seed:04d}" for seed in (1, 2, 3)]
    datasets = [
        (transition_counts(static_runs), "Static / Compressed-Time\nall transitions"),
        (transition_counts(cons_runs), "Mixed change / Conservative\ncandidate transitions"),
        (transition_counts(comp_runs), "Mixed change / Compressed-Time\nall transitions"),
        (transition_counts(comp_runs, reference_only=True), "Mixed change / Compressed-Time\nreference commits"),
    ]
    vmax = max(float(data.max()) for data, _ in datasets)
    fig, axes = plt.subplots(2, 2, figsize=(7.45, 5.35))
    for index, (ax, (data, title)) in enumerate(zip(axes.flat, datasets)):
        overlay_heatmap(ax, data, title, vmax)
        ax.title.set_fontsize(8.0)
        panel_label(ax, f"({chr(97 + index)})")
    cax = fig.add_axes([0.22, 0.055, 0.56, 0.025])
    sm = mpl.cm.ScalarMappable(norm=LogNorm(vmin=1, vmax=vmax), cmap="inferno")
    cbar = fig.colorbar(sm, cax=cax, orientation="horizontal")
    cbar.set_label("Number of logged state transitions across three repeat replays")
    fig.subplots_adjust(wspace=0.08, hspace=0.16, bottom=0.12)
    save(fig, "fig07_lilocbench_spatial_heatmaps")


def rolling_median(values, width=7):
    result = []
    for i in range(len(values)):
        lo, hi = max(0, i - width // 2), min(len(values), i + width // 2 + 1)
        result.append(float(np.median(values[lo:hi])))
    return np.asarray(result)


def figure_08_runtime_and_memory() -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.45, 3.1))
    specs = [
        ("formal_v1a_S03_P_seed0001", "Controlled S3", BLUE),
        ("lilocbench_lt_changes_dynamics0_compressed_time_P_seed0001", "LILocBench mixed", RED),
    ]
    for run_id, label, color in specs:
        rows = read_sessions(run_id)
        session = np.array([r["session_id"] for r in rows])
        timing = np.array([r["timing_ms"]["total"] / 1000 for r in rows])
        rss = np.array([r["resources"]["algorithm_rss_bytes"] / (1024**2) for r in rows])
        ax1.plot(session, rolling_median(timing), color=color, label=label)
        ax2.plot(session, rss, color=color, label=label)
    ax1.set(xlabel="Session", ylabel="Update time (s)", title="Session processing time\n(7-session median)")
    ax2.set(xlabel="Session", ylabel="Algorithm RSS (MiB)", title="Resident memory\n(representative runs)")
    for index, ax in enumerate((ax1, ax2)):
        ax.grid(axis="y", color="#E5E7EB", lw=0.7)
        ax.legend(frameon=False)
        panel_label(ax, f"({chr(97 + index)})")
    fig.subplots_adjust(wspace=0.28, bottom=0.18)
    save(fig, "fig08_runtime_and_memory")


def write_manifest() -> None:
    captions = [
        ("fig01_system_overview", "System overview from localized scans to staged maps and atomic history."),
        ("fig02_temporal_memory_and_fsm", "Multi-scale confidence and reversible addition/removal state machines."),
        ("fig03_experimental_design", "Controlled map, patrol, changed objects, and the complete evaluation matrix."),
        ("fig04_controlled_duration_response", "Planning and spatial response as obstacle duration increases."),
        ("fig05_controlled_lifecycle", "Candidate and semi-static state trajectories for persistent addition and removal."),
        ("fig05b_controlled_map_outputs", "Final controlled planning-map additions and removals against ground-truth footprints."),
        ("fig06_lilocbench_profile_comparison", "Conservative versus Compressed-Time behavior on LILocBench."),
        ("fig07_lilocbench_spatial_heatmaps", "Spatial distribution of state transitions and reference commits."),
        ("fig08_runtime_and_memory", "Representative session processing time and algorithm resident memory."),
    ]
    with (OUT / "figure_manifest.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["figure", "png", "pdf", "caption"])
        for stem, caption in captions:
            writer.writerow([stem, f"{stem}.png", f"{stem}.pdf", caption])


def main() -> None:
    setup_style()
    figure_01_system_overview()
    figure_02_temporal_memory_and_fsm()
    figure_03_experimental_design()
    figure_04_controlled_duration_response()
    figure_05_controlled_lifecycle()
    figure_05b_controlled_map_outputs()
    figure_06_profile_comparison()
    figure_07_spatial_heatmaps()
    figure_08_runtime_and_memory()
    write_manifest()
    print(f"Generated 9 publication figures in {OUT}")


if __name__ == "__main__":
    main()
