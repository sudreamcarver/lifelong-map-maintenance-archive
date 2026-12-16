#!/usr/bin/env python3
"""Regenerate the Robotica Figure 7 (external comparison) in print-safe grayscale.

Reads paper_data/experiment_data_bundle/tables/external_comparison_runs.csv (three repeats per method and
sequence) and writes fig09_external_comparison.{pdf,png,svg} to the manuscript
figure directory and paper/figures.
"""
from pathlib import Path
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CSV = ROOT / "paper_data" / "experiment_data_bundle" / "tables" / "external_comparison_runs.csv"
OUT = ROOT / "paper" / "ROB" / "paper" / "figures"
OUT2 = ROOT / "paper" / "figures"
INK = "#202020"

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans"],
    "font.size": 8,
    "axes.titlesize": 9,
    "axes.labelsize": 8,
    "xtick.labelsize": 7,
    "ytick.labelsize": 7,
    "pdf.fonttype": 42,
    "svg.fonttype": "none",
    "lines.solid_capstyle": "butt",
    "lines.dash_capstyle": "butt",
    "lines.solid_joinstyle": "miter",
    "patch.linewidth": 0.8,
})

rows = list(csv.DictReader(CSV.open()))
fig, axes = plt.subplots(1, 2, figsize=(7.45, 3.35), sharey=True)
fig.subplots_adjust(left=.10, right=.98, bottom=.25, top=.80, wspace=.18)
for ax, seq, label in zip(axes, ["static_0", "dynamics_0"], ["(a)", "(b)"]):
    for i, method in enumerate(["Proposed", "Stefanini (2022)", "CSMUL backend"]):
        subset = [r for r in rows if r["sequence"] == seq and r["method"] == method]
        adds = np.mean([int(r["effective_added"]) for r in subset])
        rem = np.mean([int(r["effective_removed"]) for r in subset])
        ax.bar(i, adds, width=.52, color="#555555", ec=INK, lw=.65,
               label="Added" if i == 0 else None)
        ax.bar(i, rem, bottom=adds, width=.52, color="#D5D5D5", ec=INK, lw=.65,
               label="Removed" if i == 0 else None)
        total = [int(r["effective_total"]) for r in subset]
        ax.scatter(i + np.linspace(-.11, .11, len(total)) if len(total) > 1 else [i],
                   total, s=22, facecolors="white", edgecolors=INK, zorder=4,
                   clip_on=False)
        ax.text(i, max(total) + 14, f"{adds + rem:.1f}".removesuffix(".0"),
                ha="center", va="bottom")
    ax.set_title(seq, pad=10)
    ax.text(0, 1.13, label, transform=ax.transAxes, fontweight="bold", fontsize=10)
    ax.set_xticks(range(3), ["Proposed\n(n = 3)", "Stefanini\n(n = 3)",
                             "CSMUL backend\n(n = 3)"])
    ax.set_ylim(0, 405)
    ax.set_xlim(-.55, 2.55)
    ax.set_yticks([0, 100, 200, 300, 400])
    ax.grid(axis="y", color="#E5E5E5")
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
axes[0].set_ylabel("Changed cells outside boundary band")
fig.legend(*axes[0].get_legend_handles_labels(), loc="lower center",
           bbox_to_anchor=(.5, .005), ncol=2, frameon=False)

for out in (OUT, OUT2):
    out.mkdir(parents=True, exist_ok=True)
    fig.savefig(out / "fig09_external_comparison.pdf", bbox_inches="tight", pad_inches=.10)
    fig.savefig(out / "fig09_external_comparison.svg", bbox_inches="tight", pad_inches=.10)
    fig.savefig(out / "fig09_external_comparison.png", dpi=600, bbox_inches="tight", pad_inches=.10)
plt.close(fig)
print("wrote", OUT / "fig09_external_comparison.pdf")
