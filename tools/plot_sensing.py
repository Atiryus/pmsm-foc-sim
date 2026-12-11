#!/usr/bin/env python3
"""Speed ripple caused by each measurement imperfection, and what the
firmware counter-measures recover.

Usage:
    sim_sensing 300 0.3 > sensing_300.csv
    python tools/plot_sensing.py sensing_300.csv docs/sensing_ripple.png
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"
RED, BLUE, GREY = "#c1121f", "#0b4f8a", "#9c9c9c"


def dominant(r):
    h = {"1×fe": float(r["h1_fe"]), "2×fe": float(r["h2_fe"]), "6×fe": float(r["h6_fe"])}
    top = max(h, key=h.get)
    total = float(r["ripple_rms"]) * 2 ** 0.5
    # a clean harmonic explains most of the ripple; noise spreads over all frequencies
    return top if total > 0 and h[top] > 0.4 * total else "broadband"


def main(src, out):
    rows = list(csv.DictReader(open(src)))
    fixes = {"offset + calibration", "dead-time + compensation", "all + calibration + comp"}
    rows = [r for r in rows if r["case"] != "ideal"]
    names = [r["case"] for r in rows]
    vals = [float(r["speed_pp_rpm"]) for r in rows]
    cols = [BLUE if n in fixes else RED for n in names]

    fig, ax = plt.subplots(figsize=(10, 4.8))
    y = list(range(len(rows)))[::-1]
    ax.barh(y, vals, color=cols, height=0.62)
    for yi, v, r in zip(y, vals, rows):
        tag = dominant(r) if v > 0.05 else "removed"
        ax.text(v + 0.6, yi, f"{v:.1f} rpm  ·  {tag}" if v >= 0.1 else f"{v:.2f} rpm  ·  {tag}",
                va="center", fontsize=8.5, color=INK2)
    ax.set_yticks(y)
    ax.set_yticklabels(names, fontsize=9, color=INK)
    ax.set_xlim(0, max(vals) * 1.32)
    ax.set_xlabel("speed ripple, peak to peak [rpm]  (300 rpm, 0.3 N·m)", fontsize=8.5, color=INK2)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8, length=0)
    ax.grid(True, axis="x", color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    ax.set_title("A 0.1 A sensor offset dominates; start-up calibration removes it",
                 loc="left", fontsize=11.5, color=INK, pad=10)
    ax.text(0, -2.0, "red: imperfection alone   blue: with the firmware counter-measure   "
            "(gain mismatch needs a known test current to calibrate, so it stays)",
            fontsize=8, color=INK2, transform=ax.get_yaxis_transform())
    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
