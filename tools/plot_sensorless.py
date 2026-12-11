#!/usr/bin/env python3
"""Sensorless start-up and observer accuracy.

Usage:
    sim_sensorless 1500 0.2 0.6 typical > sensorless_1500.csv
    sim_observer > observer_sweep.csv
    python tools/plot_sensorless.py sensorless_1500.csv observer_sweep.csv docs/sensorless.png
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"
RED, BLUE, GREY, ORANGE = "#c1121f", "#0b4f8a", "#9c9c9c", "#d97706"
STATE_BG = ["#e6e6e6", "#f3f3f3", "#fdf1dc", "#ffffff"]          # align, I/f, merge, closed
STATE_NAME = ["align", "I/f", "merge", "sensorless FOC"]


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8, length=0)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def shade(ax, t, st):
    start = 0
    for i in range(1, len(st) + 1):
        if i == len(st) or st[i] != st[start]:
            ax.axvspan(t[start], t[i - 1], color=STATE_BG[int(st[start])], lw=0, zorder=0)
            start = i


def main(run_csv, sweep_csv, out):
    r = list(csv.DictReader(open(run_csv)))
    f = lambda k: [float(x[k]) for x in r]
    t, st = f("t"), f("state")
    speed, est, ref, err, load = f("speed_rpm"), f("speed_est_rpm"), f("speed_ref_rpm"), f("angle_err_deg"), f("load")

    fig = plt.figure(figsize=(12, 6.4))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1], height_ratios=[1.6, 1], hspace=0.28, wspace=0.22)
    a1, a2, a3 = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[:, 1])

    # speed
    shade(a1, t, st)
    a1.plot(t, ref, color=GREY, lw=1.2, ls="--", label="reference (I/f frequency, then ramp)")
    a1.plot(t, est, color=ORANGE, lw=1.2, label="observer estimate")
    a1.plot(t, speed, color=INK, lw=1.6, label="true speed")
    t_step = next(ti for ti, l, l0 in zip(t, load, [load[0]] * len(load)) if l != l0)
    a1.axvline(t_step, color=INK2, lw=0.8, ls=":")
    a1.text(t_step + 0.02, 300, f"load {load[0]:.1f} → {load[-1]:.1f} N·m", fontsize=8, color=INK2)
    starts = [next(i for i, s in enumerate(st) if s == k) for k in (0, 1, 3)]
    for i0, name in zip(starts, (STATE_NAME[0], STATE_NAME[1], STATE_NAME[3])):
        a1.text(t[i0] + 0.01, max(speed) * 1.04, name, fontsize=8, color=INK2)
    a1.set_ylim(min(-50, min(speed) - 50), max(speed) * 1.12)
    a1.set_xlim(t[0], t[-1])
    a1.set_ylabel("speed [rpm]", fontsize=8.5, color=INK2)
    a1.legend(fontsize=8, frameon=False, loc="center right")
    a1.set_title("Sensorless start from standstill (typical sensors, 1 µs dead-time)",
                 loc="left", fontsize=10.5, color=INK)
    style(a1)

    # control angle error
    shade(a2, t, st)
    a2.plot(t, err, color=INK, lw=1.1)
    a2.axhline(0, color=INK2, lw=0.6)
    a2.set_xlim(t[0], t[-1])
    a2.set_ylabel("control angle − true [deg]", fontsize=8.5, color=INK2)
    a2.set_xlabel("time [s]", fontsize=8.5, color=INK2)
    a2.text(0.35, 0.12, "align and I/f: the rotor lags the current vector by the load angle;\n"
            "at the switch-over the control angle jumps onto the observer angle",
            transform=a2.transAxes, fontsize=7.5, color=INK2)
    style(a2)

    # observer accuracy vs speed
    s = list(csv.DictReader(open(sweep_csv)))
    curves = [("ideal", GREY, "o", "exact sensors"),
              ("sensors", BLUE, "s", "sensor noise, ADC, residual offset"),
              ("dead-time", RED, "^", "1 µs dead-time, no compensation"),
              ("dt + comp", ORANGE, "v", "1 µs dead-time + compensation"),
              ("L -20 %", "#6b4c9a", "D", "inductance 20 % low (saturation)")]
    for name, col, mk, label in curves:
        rows = [x for x in s if x["condition"] == name]
        a3.plot([float(x["rpm"]) for x in rows], [max(float(x["rms_err_deg"]), 0.01) for x in rows],
                color=col, marker=mk, ms=4, lw=1.3, label=label)
    hot = [float(x["rms_err_deg"]) for x in s if x["condition"] == "hot motor"]
    a3.axvline(300, color=INK2, lw=0.8, ls=":")
    a3.text(315, 0.025, "handover 300 rpm", fontsize=8, color=INK2)
    a3.set_xscale("log")
    a3.set_yscale("log")
    a3.set_ylim(0.02, 40)
    a3.set_xlabel("speed [rpm]  (0.3 N·m, encoder in control)", fontsize=8.5, color=INK2)
    a3.set_ylabel("observer angle error, rms [deg]", fontsize=8.5, color=INK2)
    a3.legend(fontsize=7.5, frameon=False, loc="upper right")
    a3.set_title("Observer error grows as the back-EMF shrinks", loc="left", fontsize=10.5, color=INK)
    a3.text(0, -0.135, f"R +30 % (hot motor): ≤ {max(hot):.2f}° at every speed. With id = 0 the current is\n"
            "in phase with the back-EMF, so a wrong R changes its size, not its angle.",
            transform=a3.transAxes, fontsize=7.5, color=INK2)
    style(a3)

    fig.savefig(out, dpi=150, bbox_inches="tight", facecolor="white")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
