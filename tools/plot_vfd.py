#!/usr/bin/env python3
"""Plots the V/f drive scenarios of step 5: low-speed boost, slip compensation
and the current limit, speed on top and current below.

Usage (the Makefile's "plots" target runs the scenarios first):
    python tools/plot_vfd.py build docs/vfd.png
"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"
BLUE, ORANGE, GREY, RED = "#257de0", "#f47230", "#9c9c9c", "#c1121f"
LOAD_T = 1.5


def load(d, name):
    rows = list(csv.DictReader(open(os.path.join(d, name + ".csv"))))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8, length=0)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def vline(ax, x, label=None, y=None):
    ax.axvline(x, color=INK2, linewidth=0.8, linestyle=(0, (2, 3)))
    if label:
        ax.text(x + 0.03, y, label, fontsize=7.5, color=INK2, va="top")


def main(d, out):
    fig, axes = plt.subplots(2, 3, figsize=(13, 5.6),
                             gridspec_kw=dict(height_ratios=[1.25, 1], hspace=0.14, wspace=0.18))

    # 1) 5 Hz, rated load step: boost
    cases = [("lo_plain", "plain V/f", RED, 1.3),
             ("lo_boost12", "manual boost 12 V", GREY, 1.6),
             ("lo_auto", "auto boost", ORANGE, 1.6),
             ("lo_auto+slip", "auto boost + slip comp.", BLUE, 1.8)]
    ax_s, ax_i = axes[0][0], axes[1][0]
    for name, label, col, lw in cases:
        r = load(d, name)
        ax_s.plot(r["t"], r["speed_rpm"], color=col, linewidth=lw, label=label)
        ax_i.plot(r["t"], r["i_peak"], color=col, linewidth=lw * 0.8)
    ax_s.axhline(150, color=INK2, linewidth=0.8, linestyle=(0, (4, 3)))
    ax_s.set_ylim(-10, 200)
    ax_s.set_title("5 Hz (150 rpm), rated load at 1.5 s", loc="left", fontsize=10.5, color=INK)
    vline(ax_s, LOAD_T, "5 N·m", 195)
    vline(ax_i, LOAD_T)
    ax_i.set_ylim(0, 8)
    ax_s.legend(loc="lower left", bbox_to_anchor=(0.06, 0.03), frameon=False, fontsize=7.5,
                labelcolor=INK2)

    # 2) 25 Hz, rated load step: slip compensation
    ax_s, ax_i = axes[0][1], axes[1][1]
    for name, label, col in [("mid_auto", "without slip compensation", ORANGE),
                             ("mid_auto+slip", "with slip compensation", BLUE)]:
        r = load(d, name)
        ax_s.plot(r["t"], r["speed_rpm"], color=col, linewidth=1.7, label=label)
        ax_i.plot(r["t"], r["i_peak"], color=col, linewidth=1.3)
    ax_s.axhline(750, color=INK2, linewidth=0.8, linestyle=(0, (4, 3)))
    ax_s.set_ylim(550, 800)
    ax_s.set_title("25 Hz (750 rpm), rated load at 1.5 s", loc="left", fontsize=10.5, color=INK)
    vline(ax_s, LOAD_T, "5 N·m", 795)
    vline(ax_i, LOAD_T)
    ax_i.set_ylim(0, 8)
    ax_s.legend(loc="lower right", frameon=False, fontsize=7.5, labelcolor=INK2)

    # 3) 0.1 s ramp to 50 Hz with 3 N m: current limit
    ax_s, ax_i = axes[0][2], axes[1][2]
    for name, label, col in [("fast_auto+slip", "no current limit", RED),
                             ("fast_auto+slip+limit", "current limit 1.5 × rated", BLUE)]:
        r = load(d, name)
        ax_s.plot(r["t"], r["speed_rpm"], color=col, linewidth=1.7, label=label)
        ax_i.plot(r["t"], r["i_peak"], color=col, linewidth=1.1)
    r = load(d, "fast_auto+slip")
    ax_s.plot(r["t"], r["ref_rpm"], color=GREY, linewidth=1.2, linestyle=(0, (4, 3)), label="ramp 0.1 s")
    ax_i.axhline(1.5 * 2.94 * 2 ** 0.5, color=INK2, linewidth=0.8, linestyle=(0, (4, 3)))
    ax_i.text(0.98, 1.5 * 2.94 * 2 ** 0.5 + 0.4, "limit", fontsize=7.5, color=INK2, ha="right")
    ax_s.set_ylim(-50, 1700)
    ax_i.set_ylim(0, 22)
    for ax in (ax_s, ax_i):
        ax.set_xlim(0, 1.0)
    ax_s.set_title("0.1 s ramp to 50 Hz, 3 N·m load", loc="left", fontsize=10.5, color=INK)
    ax_s.legend(loc="lower right", frameon=False, fontsize=7.5, labelcolor=INK2)

    for c in range(3):
        style(axes[0][c]); style(axes[1][c])
        axes[0][c].tick_params(labelbottom=False)
        axes[1][c].set_xlabel("time [s]", fontsize=8.5, color=INK2)
        if c < 2:
            axes[0][c].set_xlim(0, 3); axes[1][c].set_xlim(0, 3)
    axes[0][0].set_ylabel("speed [rpm]", fontsize=8.5, color=INK2)
    axes[1][0].set_ylabel("current |i| [A peak]", fontsize=8.5, color=INK2)
    fig.suptitle("V/f drive of a 0.75 kW induction motor: boost, slip compensation, current limit",
                 x=0.07, ha="left", fontsize=12, color=INK, y=0.995)
    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
