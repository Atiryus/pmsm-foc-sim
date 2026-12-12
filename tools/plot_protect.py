#!/usr/bin/env python3
"""Plots step 6: a braking stop against the DC link, and a mains dip with
and without a speed search.

Usage (the Makefile's "plots" target runs the scenarios first):
    python tools/plot_protect.py build docs/protect.png
"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"
BLUE, ORANGE, GREY, RED = "#257de0", "#f47230", "#9c9c9c", "#c1121f"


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


def hline(ax, y, text, x_text, dy):
    ax.axhline(y, color=INK2, linewidth=0.8, linestyle=(0, (4, 3)))
    ax.text(x_text, y + dy, text, fontsize=7.5, color=INK2, ha="right", va="bottom")


def trips(r):
    """times at which the fault code changes to non-zero or the trip count steps"""
    out, last = [], 0
    for t, st, f in zip(r["t"], r["state"], r["fault"]):
        if st >= 3 and last < 3:
            out.append((t, int(f)))
        last = st
    return out


NAMES = {1: "OC", 2: "OV", 3: "UV", 4: "OL"}


def main(d, out):
    fig, axes = plt.subplots(2, 2, figsize=(12, 5.8),
                             gridspec_kw=dict(height_ratios=[1.2, 1], hspace=0.14, wspace=0.16))

    # left: stop from 1500 rpm in 1 s with 4x inertia
    ax_s, ax_v = axes[0][0], axes[1][0]
    cases = [("decel_none", "no OV handling: OV trip, coasts", RED),
             ("decel_ovstall", "OV stall: slower deceleration", ORANGE),
             ("decel_brake", "brake chopper + 150 Ω", BLUE)]
    for name, label, col in cases:
        r = load(d, name)
        ax_s.plot(r["t"], r["speed_rpm"], color=col, linewidth=1.7, label=label)
        ax_v.plot(r["t"], r["vdc"], color=col, linewidth=1.3)
        for t, f in trips(r):
            ax_v.plot([t], [400], marker="x", color=col, markersize=7, mew=1.8)
            ax_v.text(t + 0.12, 402, NAMES.get(f, "?") + " trip", fontsize=7.5, color=col, va="bottom")
    hline(ax_v, 400, "OV trip 400 V", 9.9, 3)
    ax_v.axhline(370, color=GREY, linewidth=0.6, linestyle=(0, (2, 3)))
    ax_v.text(2.7, 352, "OV stall from 370 V, chopper on at 380 V", fontsize=7.5, color=INK2, ha="left", va="top")
    for ax in (ax_s, ax_v):
        ax.set_xlim(2.0, 10.0)
    ax_s.set_ylim(-50, 1650)
    ax_v.set_ylim(290, 425)
    ax_s.set_title("Stop from 1500 rpm in 1 s, 4 × inertia (247 J)", loc="left", fontsize=10.5, color=INK)
    ax_s.legend(loc="upper right", frameon=False, fontsize=7.5, labelcolor=INK2)
    ax_s.set_ylabel("speed [rpm]", fontsize=8.5, color=INK2)
    ax_v.set_ylabel("DC bus [V]", fontsize=8.5, color=INK2)

    # right: mains dip at 40 Hz
    ax_s, ax_i = axes[0][1], axes[1][1]
    for name, label, col, lw in [("dip_nosearch", "restart from 0 Hz", RED, 1.4),
                                 ("dip_search", "restart with speed search", BLUE, 1.8)]:
        r = load(d, name)
        ax_s.plot(r["t"], r["speed_rpm"], color=col, linewidth=lw, label=label)
        ax_i.plot(r["t"], r["i_peak"], color=col, linewidth=1.0)
        for t, f in trips(r):
            if f == 1:
                ax_i.plot([t], [10.4], marker="x", color=col, markersize=7, mew=1.8)
    r = load(d, "dip_search")
    on = [t for t, s in zip(r["t"], r["search"]) if s > 0]
    if on:
        ax_s.axvspan(min(on), max(on), color=BLUE, alpha=0.08, linewidth=0)
        ax_s.text(min(on) + 0.01, 1290, "search", fontsize=7.5, color=BLUE)
    ax_s.axvspan(1.0, 1.3, color=GREY, alpha=0.15, linewidth=0)
    ax_s.text(1.02, 1290, "mains off", fontsize=7.5, color=INK2)
    ax_i.axvspan(1.0, 1.3, color=GREY, alpha=0.15, linewidth=0)
    hline(ax_i, 10.4, "OC trip 10.4 A", 2.95, 0.3)
    ax_i.text(1.36, 11.6, "× = OC trip, 3 retries, then lockout", fontsize=7.5, color=RED)
    for ax in (ax_s, ax_i):
        ax.set_xlim(0.8, 3.0)
    ax_s.set_ylim(-50, 1350)
    ax_i.set_ylim(0, 13)
    ax_s.set_title("Mains dip at 40 Hz (1200 rpm), 0.5 N·m", loc="left", fontsize=10.5, color=INK)
    ax_s.legend(loc="lower right", frameon=False, fontsize=7.5, labelcolor=INK2)
    ax_i.set_ylabel("current |i| [A peak]", fontsize=8.5, color=INK2)

    for row in axes:
        for ax in row:
            style(ax)
    for c in range(2):
        axes[0][c].tick_params(labelbottom=False)
        axes[1][c].set_xlabel("time [s]", fontsize=8.5, color=INK2)
    fig.suptitle("Protections of the V/f drive: braking energy and restart after a mains dip",
                 x=0.07, ha="left", fontsize=12, color=INK, y=0.995)
    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
