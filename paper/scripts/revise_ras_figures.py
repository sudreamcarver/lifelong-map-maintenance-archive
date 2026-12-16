#!/usr/bin/env python3
"""Regenerate RAS Figures 1, 3, 5 and 8 from the existing archived inputs.

The shared publication figures and all experimental records remain untouched.
Exports include editable PDF/SVG, 300-dpi previews, alignment and crop records.
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib import patches
from matplotlib.transforms import ScaledTranslation

from audit_panel_alignment import require_matplotlib_panel_alignment
import generate_publication_figures as original

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "paper/RAS/paper/figures"
BLUE, GREEN, RED = original.BLUE, original.GREEN, original.RED
ORANGE, PURPLE, DARK, GRAY = original.ORANGE, original.PURPLE, original.DARK, original.GRAY


def configure():
    original.setup_style()
    mpl.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["DejaVu Sans"],
        "font.size": 8, "axes.titlesize": 9, "axes.labelsize": 8,
        "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
        "legend.fontsize": 7.5, "pdf.fonttype": 42, "svg.fonttype": "none",
    })
    OUT.mkdir(parents=True, exist_ok=True)


def panel_label(fig, ax, label, dx=-20, dy=16):
    transform = ax.transAxes + ScaledTranslation(dx / 72, dy / 72, fig.dpi_scale_trans)
    ax.text(0, 1, label, transform=transform, fontsize=10, weight="bold",
            va="bottom", ha="left", clip_on=False)


def export(fig, stem):
    fig.canvas.draw()
    require_matplotlib_panel_alignment(
        fig, json_out=OUT / f"{stem}.alignment.json",
        tolerance_pt=1.5, gutter_tolerance_pt=1.5, strict=True)
    fig.savefig(OUT / f"{stem}.pdf", facecolor="white", bbox_inches="tight", pad_inches=.10)
    fig.savefig(OUT / f"{stem}.svg", facecolor="white", bbox_inches="tight", pad_inches=.10)
    fig.savefig(OUT / f"{stem}.png", dpi=300, facecolor="white", bbox_inches="tight", pad_inches=.10)
    plt.close(fig)


def node(ax, x, y, w, h, text, color):
    rectangle = patches.FancyBboxPatch(
        (x, y), w, h, boxstyle="round,pad=0.006,rounding_size=0.012",
        fc=color, ec=DARK, lw=0.9)
    ax.add_patch(rectangle)
    label = ax.text(x + w / 2, y + h / 2, text, ha="center", va="center",
                    fontsize=8.2, color=DARK, linespacing=1.2)
    return rectangle, label


def line(ax, start, end, arrow=True):
    if arrow:
        ax.annotate("", xy=end, xytext=start,
                    arrowprops={"arrowstyle": "-|>", "color": GRAY,
                                "lw": 1.0, "shrinkA": 2, "shrinkB": 2})
    else:
        ax.plot([start[0], end[0]], [start[1], end[1]], color=GRAY, lw=1.0)


def figure_1():
    # Keep the established batch entry point on the revised RAS system figure.
    from redraw_ras_system_figures import system
    system()


def figure_3():
    fig, (map_ax, table_ax) = plt.subplots(1, 2, figsize=(7.45, 4.4))
    fig.subplots_adjust(left=.075, right=.985, bottom=.31, top=.85, wspace=.24)
    base, extent = original.load_map(
        ROOT / "src/lifelong_map_maintain/maps/temporal_benchmark/reference.yaml")
    map_ax.imshow(base, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
    patrol = yaml.safe_load((ROOT / "src/lifelong_map_maintain/config/formal_patrol.yaml").read_text())["waypoints"]
    px = [p["x"] for p in patrol] + [patrol[0]["x"]]
    py = [p["y"] for p in patrol] + [patrol[0]["y"]]
    route, = map_ax.plot(px, py, "-o", color=BLUE, ms=3.5, lw=1.3)
    added = patches.Rectangle((-2.25, -1.25), .5, .5, fc=RED, ec="white", lw=.8)
    removed = patches.Circle((1.78393, -1.24038), .5, fc=PURPLE, ec="white", lw=.8)
    map_ax.add_patch(added)
    map_ax.add_patch(removed)
    for index, point in enumerate(patrol, 1):
        map_ax.annotate(str(index), (point["x"], point["y"]), xytext=(4, 4),
                        textcoords="offset points", color=BLUE, fontsize=7.5, weight="bold")
    map_ax.set(xlabel="$x$ (m)", ylabel="$y$ (m)",
               xlim=(-5.4, 4.7), ylim=(-4.6, 4.3))
    map_ax.set_title("Controlled map and patrol", pad=16)
    table_ax.axis("off")
    table_ax.set_title("Scenario coverage", pad=16)
    rows = [
        ["Controlled", "S0", "Static reference"],
        ["Controlled", "S2", "Box: 1 / 3 / 10 /\n50 sessions"],
        ["Controlled", "S3", "Persistent addition"],
        ["Controlled", "S4", "Persistent removal"],
        ["LILocBench", "static_0", "Nominally static"],
        ["LILocBench", "dynamics_0", "Short-term dynamics"],
        ["LILocBench", "lt_changes_0", "Long-term change"],
        ["LILocBench", "lt_changes_\ndynamics_0", "Combined change"],
    ]
    table = table_ax.table(cellText=rows, colLabels=["Source", "Scenario", "Condition"],
                           colWidths=[.25, .32, .43], cellLoc="left", colLoc="left",
                           bbox=[0, 0, 1, 1])
    table.auto_set_font_size(False)
    table.set_fontsize(7)
    heights = [.09, .09, .13, .09, .09, .09, .09, .09, .14]
    for (row, column), cell in table.get_celld().items():
        cell.set_height(heights[row])
        cell.PAD = .045
        cell.set_edgecolor("#CCD2D8")
        cell.set_linewidth(.45)
        cell.set_facecolor("#E5E7EB" if row == 0 else ("#F8FAFC" if row <= 4 else "#FFF7ED"))
        if row == 0:
            cell.set_text_props(weight="bold")
    fig.canvas.draw()
    a, b = map_ax.get_position(), table_ax.get_position()
    table_ax.set_position([b.x0, a.y0, b.width, a.height])
    panel_label(fig, map_ax, "(a)", dy=16)
    panel_label(fig, table_ax, "(b)", dy=16)
    fig.legend([route, added, removed], ["Whole-map patrol", "Added box", "Removed cylinder"],
               loc="lower center", bbox_to_anchor=(.5, .115), frameon=False,
               ncol=3, handlelength=1.5, columnspacing=1.6)
    fig.text(.5, .035, "Three repeats per group/profile; bag repeats use identical input.\n"
             "Conservative and Compressed-Time profiles are evaluated separately.",
             ha="center", va="bottom", fontsize=7.3, color=GRAY)
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for cell in table.get_celld().values():
        area, text = cell.get_window_extent(renderer), cell.get_text().get_window_extent(renderer)
        if text.width > area.width - 2 or text.height > area.height - 1:
            raise RuntimeError(f"Table text overflow: {cell.get_text().get_text()}")
    export(fig, "fig03_experimental_design")


def figure_5():
    fig, axes = plt.subplots(1, 2, figsize=(7.45, 3.75))
    fig.subplots_adjust(left=.085, right=.985, bottom=.29, top=.79, wspace=.31)
    specifications = [
        ("formal_v1a_S03_P_seed", "add_candidate", "semi_static_occupied", "Persistent addition", ORANGE, RED),
        ("formal_v1a_S04_P_seed", "remove_candidate", "semi_static_free", "Persistent removal", PURPLE, GREEN),
    ]
    for index, (prefix, candidate_key, semi_key, title, c1, c2) in enumerate(specifications):
        run_ids = [f"{prefix}{seed:04d}" for seed in (1, 2, 3)]
        candidate, reports = original.aligned_state_series(run_ids, candidate_key)
        semi, _ = original.aligned_state_series(run_ids, semi_key)
        for times, _values in candidate + semi:
            if not np.all(np.diff(times) > 0):
                raise RuntimeError("State timestamps must be strictly increasing")
        time, candidates = original.interpolate_runs(candidate)
        semi_time, semi_static = original.interpolate_runs(semi)
        if not np.allclose(time, semi_time):
            raise RuntimeError("State series must share the same interpolation grid")
        ax = axes[index]
        for values, color, label in [(candidates, c1, "Candidate"), (semi_static, c2, "Semi-static")]:
            ax.fill_between(time, values.min(axis=0), values.max(axis=0), color=color, alpha=.16, lw=0)
            ax.plot(time, values.mean(axis=0), color=color, label=label)
        ax.axvline(0, color=DARK, ls="--", lw=1, label="World event")
        for key, letter, color in [("candidate_detection_latency_s", "C", c1),
                                    ("planning_promotion_latency_s", "P", c2)]:
            latency = np.mean([event[key] for event in reports])
            ax.axvline(latency, color=color, ls=":", lw=1)
            ax.annotate(letter, xy=(latency, 1), xycoords=("data", "axes fraction"),
                        xytext=(0, 5), textcoords="offset points", ha="center",
                        va="bottom", color=color, weight="bold", fontsize=8, clip_on=False)
        ax.set(xlabel="Time after world event (s)", ylabel="Cells in publication state")
        ax.set_title(title, pad=25)
        ax.grid(axis="y", color="#E5E7EB", lw=.6)
        ax.legend(loc="upper center", bbox_to_anchor=(.5, -.29), frameon=False,
                  ncol=3, handlelength=1.3, handletextpad=.4, columnspacing=.8, fontsize=7.0)
        panel_label(fig, ax, f"({chr(97 + index)})", dy=25)
    export(fig, "fig05_controlled_lifecycle")


def densest_windows(mask, side=100):
    """Two deterministic non-overlapping 5 m windows, measured in grid cells."""
    summed = np.pad(mask.astype(np.int64), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    scores = summed[side:, side:] - summed[:-side, side:] - summed[side:, :-side] + summed[:-side, :-side]
    scores = scores.copy()
    windows = []
    for _ in range(2):
        y, x = np.unravel_index(np.argmax(scores), scores.shape)
        windows.append((int(y), int(y + side), int(x), int(x + side)))
        scores[max(0, y - side - 15):y + side + 15,
               max(0, x - side - 15):x + side + 15] = -1
    return windows


def square_crop(crop, shape):
    y0, y1, x0, x1 = crop
    side = min(max(y1 - y0, x1 - x0), min(shape))
    y0 = max(0, min(shape[0] - side, (y0 + y1 - side) // 2))
    x0 = max(0, min(shape[1] - side, (x0 + x1 - side) // 2))
    return int(y0), int(y0 + side), int(x0), int(x0 + side)


def map_panel(ax, background, mask, crop, scale_m):
    y0, y1, x0, x1 = crop
    ax.imshow(background[y0:y1, x0:x1], cmap="gray", vmin=0, vmax=1,
               origin="upper", interpolation="nearest", rasterized=True)
    overlay = np.zeros((y1 - y0, x1 - x0, 4))
    overlay[mask[y0:y1, x0:x1]] = mpl.colors.to_rgba(RED)
    ax.imshow(overlay, origin="upper", interpolation="nearest", rasterized=True)
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_box_aspect(1)
    for spine in ax.spines.values():
        spine.set_linewidth(.6)
        spine.set_color("#B8C0C9")
    fraction = scale_m / (.05 * (x1 - x0))
    ax.plot([.02, .02 + fraction], [-.10, -.10], transform=ax.transAxes,
            color=DARK, lw=1.4, clip_on=False)
    ax.text(.02 + fraction + .04, -.10, f"{scale_m:g} m", transform=ax.transAxes,
            va="center", fontsize=6.7, clip_on=False, color=DARK)


def figure_8():
    static = [f"lilocbench_static0_compressed_time_P_seed{seed:04d}" for seed in (1, 2, 3)]
    conservative = [f"lilocbench_lt_changes_dynamics0_conservative_P_seed{seed:04d}" for seed in (1, 2, 3)]
    compressed = [f"lilocbench_lt_changes_dynamics0_compressed_time_P_seed{seed:04d}" for seed in (1, 2, 3)]
    masks = [original.transition_counts(static) > 0,
             original.transition_counts(conservative) > 0,
             original.transition_counts(compressed) > 0,
             original.transition_counts(compressed, reference_only=True) > 0]
    base, crop = original.map_base_and_crop()
    overview = square_crop(crop, base.shape)
    y0, y1, x0, x1 = overview
    for mask in masks:
        if int(mask[y0:y1, x0:x1].sum()) != int(mask.sum()):
            raise RuntimeError("The overview must retain every affected cell")
    background = np.where(base < 65, .12, np.where(base > 240, .98, .63))
    # Shared mixed-sequence crops allow candidate/all/commit views to be compared.
    mixed_windows = densest_windows(masks[1] | masks[2] | masks[3])
    windows = [densest_windows(masks[0]), mixed_windows, mixed_windows, mixed_windows]
    titles = ["Static / Compressed-Time: all transitions",
              "Mixed / Conservative: candidate transitions",
              "Mixed / Compressed-Time: all transitions",
              "Mixed / Compressed-Time: reference commits"]
    fig, axes = plt.subplots(4, 3, figsize=(7.45, 7.65))
    fig.subplots_adjust(left=.04, right=.98, bottom=.075, top=.89,
                        wspace=.10, hspace=.50)
    fig.canvas.draw()
    records = []
    for row, (mask, local, title) in enumerate(zip(masks, windows, titles)):
        full = axes[row, 0]
        map_panel(full, background, mask, overview, 10)
        y0, _, x0, _ = overview
        for column, (window, letter, color) in enumerate(zip(local, ("A", "B"), (BLUE, PURPLE)), 1):
            yy0, yy1, xx0, xx1 = window
            if not (y0 <= yy0 < yy1 <= y1 and x0 <= xx0 < xx1 <= x1):
                raise RuntimeError("Zoom windows must be inside the overview")
            full.add_patch(patches.Rectangle((xx0 - x0 - .5, yy0 - y0 - .5),
                           xx1 - xx0, yy1 - yy0, fill=False, ec=color, lw=.8,
                           ls="-" if column == 1 else "--"))
            map_panel(axes[row, column], background, mask, window, 1)
            for spine in axes[row, column].spines.values():
                spine.set_edgecolor(color)
                spine.set_linestyle("-" if column == 1 else "--")
            records.append({"row": row, "region": letter,
                            "pixel_bounds_y0_y1_x0_x1": list(window),
                            "active_cells_in_crop": int(mask[yy0:yy1, xx0:xx1].sum())})
        fig.canvas.draw()
        bbox = full.get_position()
        fig.text(.045, bbox.y1 + .017, f"({chr(97 + row)})  {title}",
                 fontsize=8.1, va="bottom", weight="bold", color=DARK)
    fig.canvas.draw()
    for column, heading in enumerate(("Full map", "Zoom A (5 m window)", "Zoom B (5 m window)")):
        bbox = axes[0, column].get_position()
        fig.text((bbox.x0 + bbox.x1) / 2, .958, heading, ha="center", va="top", fontsize=8.2,
                 color=DARK if column == 0 else (BLUE if column == 1 else PURPLE))
    fig.legend(handles=[patches.Patch(fc=RED, label="Cells with at least one logged transition")],
               loc="lower center", bbox_to_anchor=(.5, .012), frameon=False, fontsize=7.5)
    np.savez_compressed(OUT / "fig07_lilocbench_spatial_heatmaps.masks.npz",
                        **{f"row_{i}": mask for i, mask in enumerate(masks)})
    metadata = {"encoding": "binary union over all three repeat replays; no count/intensity scale",
                "resolution_m": .05, "crop_side_cells": 100,
                "selection": "two densest non-overlapping windows; rows b-d share mixed union crops",
                "overview_bounds": list(overview), "regions": records,
                "active_cells_per_row": [int(mask.sum()) for mask in masks]}
    (OUT / "fig07_lilocbench_spatial_heatmaps.regions.json").write_text(json.dumps(metadata, indent=2) + "\n")
    export(fig, "fig07_lilocbench_spatial_heatmaps")


def main():
    configure()
    figure_1()
    figure_3()
    figure_5()
    figure_8()
    print("Revised RAS Figures 1, 3, 5 and 8")


if __name__ == "__main__":
    main()
