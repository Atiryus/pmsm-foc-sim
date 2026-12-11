#!/usr/bin/env python3
"""Plots the open-loop V/f scenario at two target speeds side by side.

Usage:
    sim_vf 750  > vf_750.csv
    sim_vf 1500 > vf_1500.csv
    python tools/plot_vf.py vf_750.csv vf_1500.csv docs/vf_start.png
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
BLUE = "#257de0"        # measured quantity
CMD = "#9c9c9c"         # command / reference
RAMP_END, LOAD_T = 1.0, 1.5


def load(path):
    rows = list(csv.DictReader(open(path)))
    col = lambda k: [float(r[k]) for r in rows]
    return col("t"), col("speed_rpm"), col("speed_cmd_rpm"), col("ia")


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8, length=0)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def main(a, b, out):
    runs = [(load(a), "Target 750 rpm: stable"), (load(b), "Target 1500 rpm: falls out of step")]
    fig, axes = plt.subplots(2, 2, figsize=(10, 5.2), sharex=True,
                             gridspec_kw=dict(height_ratios=[1.2, 1], hspace=0.12, wspace=0.12))
    for c, ((t, spd, cmd, ia), title) in enumerate(runs):
        ax_s, ax_i = axes[0][c], axes[1][c]
        for ax in (ax_s, ax_i):
            style(ax)
            for x in (RAMP_END, LOAD_T):
                ax.axvline(x, color=INK2, linewidth=0.8, linestyle=(0, (2, 3)))
        ax_s.plot(t, spd, color=BLUE, linewidth=1.6, label="rotor speed")
        ax_s.plot(t, cmd, color=CMD, linewidth=1.4, linestyle=(0, (4, 3)), label="command", zorder=3)
        ax_s.set_ylim(-1500, 3500)
        ax_s.set_title(title, loc="left", fontsize=10.5, color=INK, pad=6)
        ax_i.plot(t, ia, color=BLUE, linewidth=0.6)
        ax_i.set_ylim(-20, 20)
        ax_i.set_xlim(0, 2.5)
        ax_i.set_xlabel("time [s]", fontsize=8.5, color=INK2)
        ax_s.text(RAMP_END + 0.02, 3300, "ramp ends", fontsize=7.5, color=INK2, va="top")
        ax_s.text(LOAD_T + 0.02, 3300, "0.6 N·m load", fontsize=7.5, color=INK2, va="top")
        if c == 0:
            ax_s.set_ylabel("speed [rpm]", fontsize=8.5, color=INK2)
            ax_i.set_ylabel("phase current $i_a$ [A]", fontsize=8.5, color=INK2)
            ax_s.legend(loc="upper left", frameon=False, fontsize=8, labelcolor=INK2,
                        handlelength=2.4, borderaxespad=0.2)
        else:
            ax_s.tick_params(labelleft=False)
            ax_i.tick_params(labelleft=False)
    fig.suptitle("Open-loop V/f start of a 400 W PMSM (310 V bus, 4 pole pairs)",
                 x=0.07, ha="left", fontsize=12, color=INK, y=0.995)
    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
