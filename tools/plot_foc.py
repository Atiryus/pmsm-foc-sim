#!/usr/bin/env python3
"""Compares open-loop V/f and sensored FOC on the same 1500 rpm profile.

Usage:
    sim_vf  1500 > vf_1500.csv
    sim_foc 1500 > foc_1500.csv
    python tools/plot_foc.py vf_1500.csv foc_1500.csv docs/foc_vs_vf.png
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"
BLUE, ORANGE, CMD = "#257de0", "#f47230", "#9c9c9c"
RAMP_END, LOAD_T = 1.0, 1.5


def load(path):
    rows = list(csv.DictReader(open(path)))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8, length=0)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for x in (RAMP_END, LOAD_T):
        ax.axvline(x, color=INK2, linewidth=0.8, linestyle=(0, (2, 3)))


def main(vf_csv, foc_csv, out):
    vf, foc = load(vf_csv), load(foc_csv)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True,
                                   gridspec_kw=dict(height_ratios=[1.3, 1], hspace=0.12))
    style(ax1)
    style(ax2)

    ax1.plot(vf["t"], vf["speed_rpm"], color=ORANGE, linewidth=1.0, label="open-loop V/f")
    ax1.plot(foc["t"], foc["speed_rpm"], color=BLUE, linewidth=1.8, label="FOC")
    ax1.plot(foc["t"], foc["speed_ref_rpm"], color=CMD, linewidth=1.3, linestyle=(0, (4, 3)),
             label="speed reference", zorder=3)
    ax1.set_ylim(-1200, 3300)
    ax1.set_ylabel("speed [rpm]", fontsize=8.5, color=INK2)
    ax1.legend(loc="upper left", frameon=False, fontsize=8, labelcolor=INK2, handlelength=2.4)
    ax1.text(RAMP_END + 0.02, 3200, "ramp ends", fontsize=7.5, color=INK2, va="top")
    ax1.text(LOAD_T + 0.02, 3200, "0.6 N·m load", fontsize=7.5, color=INK2, va="top")
    ax1.set_title("Same motor, same 1500 rpm profile: V/f falls out of step, FOC holds speed",
                  loc="left", fontsize=11, color=INK, pad=8)

    ax2.plot(foc["t"], foc["iq"], color=BLUE, linewidth=1.5)
    ax2.plot(foc["t"], foc["id"], color=ORANGE, linewidth=1.5)
    ax2.text(2.42, foc["iq"][-1] + 0.15, "$i_q$ (torque)", fontsize=8, color=INK2, ha="right", va="bottom")
    ax2.text(2.42, 0.15, "$i_d$ (held at 0)", fontsize=8, color=INK2, ha="right", va="bottom")
    ax2.set_ylim(-0.5, 2.5)
    ax2.set_xlim(0, 2.5)
    ax2.set_ylabel("FOC currents [A]", fontsize=8.5, color=INK2)
    ax2.set_xlabel("time [s]", fontsize=8.5, color=INK2)

    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
