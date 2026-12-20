#!/usr/bin/env python3
"""Render the summary charts for docs/netdisp_results.md as PNGs next to this script.

    .venv/bin/python docs/netdisp_results/make_charts.py

Numbers are copied from netdisp_results.md (run IDs in the labels); update both together.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                   # noqa: E402

OUT = Path(__file__).resolve().parent

# reference palette (dataviz skill, light mode), validated for these 5 adjacent slots
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"]
INK, INK2 = "#191919", "#666666"
GRID, AXIS, SURFACE = "#e7e7e7", "#c2c2c2", "#ffffff"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10,
    "text.color": INK, "axes.labelcolor": INK2, "axes.edgecolor": AXIS,
    "xtick.color": INK2, "ytick.color": INK, "axes.titlecolor": INK,
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE,
    "savefig.facecolor": SURFACE, "savefig.dpi": 160,
})


def style_axes(ax):
    ax.grid(axis="x", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(AXIS)
    ax.tick_params(axis="y", length=0)
    ax.tick_params(axis="x", length=0)


def bar(ax, y, width, height, color):
    return ax.barh(y, width, height=height, color=color, linewidth=0)[0]


# ---------------------------------------------------------------- chart 1
ERAS = [
    ("FPGA soft CPU renders", SERIES[0]),
    ("RV2 renders, pixels over UDP", SERIES[1]),
    ("RV2 + DAU via REGSEQ", SERIES[2]),
    ("RV2 + DAU op 6, UDP", SERIES[3]),
    ("RV2 + DAU op 6, raw EtherType", SERIES[4]),
]
FPS = [  # (label, fps, era index) in chronological order
    ("soft CPU, software render", 13, 0),
    ("soft CPU, wider L1", 16, 0),
    ("soft CPU + DAU", 29, 0),
    ("R1  pix3, no rect merge", 33, 1),
    ("R2  pix3", 51, 1),
    ("R8  fills, no fence (tears)", 25, 2),
    ("R7  pix, no fence (tears)", 38, 2),
    ("R10 fills + fence", 42, 2),
    ("R9  pix + fence", 51, 2),
    ("R16 fills, XRGB8888", 50, 3),
    ("R15 fills", 53, 3),
    ("R14 pix", 53, 3),
    ("R23 fills (same session as R24)", 53, 3),
    ("R21 pix (same session as R22)", 53, 3),
    ("R24 fills", 55, 4),
    ("R22 pix", 55, 4),
]


def chart_progression():
    fig, ax = plt.subplots(figsize=(9, 7.2))
    n = len(FPS)
    ax.set_xlim(0, 62)
    ax.set_ylim(n - 0.4, -0.9)
    for i, (label, fps, era) in enumerate(FPS):
        bar(ax, i, fps, 0.72, ERAS[era][1])
        ax.text(fps + 0.8, i, f"{fps}", va="center", ha="left", color=INK, fontsize=9.5)
    ax.set_yticks(range(n), [f[0] for f in FPS], fontsize=9.5)
    # thin separators between eras
    for i in range(1, n):
        if FPS[i][2] != FPS[i - 1][2]:
            ax.axhline(i - 0.5, color=GRID, linewidth=1.2, zorder=0)
    style_axes(ax)
    ax.set_xlabel("average fps over the LVGL benchmark (higher is better)")
    fig.suptitle("LVGL benchmark on the Wukong network display, oldest to newest",
                 x=0.02, ha="left", fontsize=13, fontweight="bold", y=0.985)
    fig.text(0.02, 0.952, "1024×600 RGB565 unless noted. RV2 = Orange Pi RV2 rendering, FPGA draws.  "
             "Rows grouped by era; run IDs refer to netdisp_results.md.\n"
             "R1-R16 used the old lvnd (lost reply -> double buffering), so they are lower bounds; "
             "R21-R24 have the fix.",
             ha="left", va="top", color=INK2, fontsize=9)
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for _, c in ERAS]
    fig.legend(handles, [e for e, _ in ERAS], loc="lower center", ncol=3, frameon=False,
               fontsize=9, bbox_to_anchor=(0.55, 0.0), handlelength=1.2, columnspacing=1.6)
    fig.subplots_adjust(left=0.30, right=0.97, top=0.885, bottom=0.15)
    fig.savefig(OUT / "fps_progression.png")
    plt.close(fig)


# ---------------------------------------------------------------- chart 2
UDP_C, RAW_C = SERIES[0], SERIES[1]
PANELS = [
    ("Frame rate, fps (higher is better)", [
        ("XRGB8888 full screen, mean of 2", 47.7, 48.85),
        ("LVGL pix -c (R21 vs R22)", 53, 55),
        ("LVGL fills -c (R23 vs R24)", 53, 55),
    ], "{:g}"),
    ("RV2 CPU time per frame, ms (lower is better)", [
        ("XRGB8888 full screen", 17.75, 13.55),
        ("RGB565 full screen", 10.8, 9.0),
    ], "{:g}"),
    ("Lost, % (lower is better)", [
        ("packets, line-rate stream", 2.06, 0.0),
        ("XRGB8888 frames arriving short", 5.25, 0.0),
    ], "{:g}%"),
]


def chart_transport():
    rows = [len(p[1]) for p in PANELS]
    fig, axes = plt.subplots(len(PANELS), 1, figsize=(9, 7.0),
                             gridspec_kw={"height_ratios": rows, "hspace": 0.75})
    h = 0.36
    for ax, (title, data, fmt) in zip(axes, PANELS):
        top = max(max(u, r) for _, u, r in data)
        ax.set_xlim(0, top * 1.16 if top else 1)
        ax.set_ylim(len(data) - 0.35, -0.65)
        for i, (label, u, r) in enumerate(data):
            for off, v, c in ((-h / 2 - 0.01, u, UDP_C), (h / 2 + 0.01, r, RAW_C)):
                if v > 0:
                    bar(ax, i + off, v, h, c)
                ax.text(v + top * 0.012, i + off, fmt.format(v), va="center", ha="left",
                        fontsize=9, color=INK)
        ax.set_yticks(range(len(data)), [d[0] for d in data], fontsize=9.5)
        ax.set_title(title, loc="left", fontsize=10.5, color=INK, pad=6)
        style_axes(ax)
    fig.suptitle("UDP/IPv4 vs raw EtherType 0x88B5, same bitstream (dispc_raw_100s2)",
                 x=0.02, ha="left", fontsize=13, fontweight="bold", y=0.985)
    fig.text(0.02, 0.952, "RV2 sending to the Wukong over GbE, fixed host tools (2026-12-05). Raw XRGB8888 fills "
             "gigabit (124.8 MB/s on the wire).\nUDP loss is silent (UdpSndbufErrors): 22,222 of 1,080,601 "
             "packets; 42 of 800 frames short. Raw lost none.", ha="left", va="top", color=INK2, fontsize=9)
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in (UDP_C, RAW_C)]
    fig.legend(handles, ["UDP / IPv4", "raw EtherType"], loc="lower center", ncol=2,
               frameon=False, fontsize=9.5, bbox_to_anchor=(0.55, 0.0), handlelength=1.2)
    fig.subplots_adjust(left=0.30, right=0.97, top=0.845, bottom=0.10)
    fig.savefig(OUT / "udp_vs_raw.png")
    plt.close(fig)


if __name__ == "__main__":
    chart_progression()
    chart_transport()
    print("wrote", OUT / "fps_progression.png", OUT / "udp_vs_raw.png")
