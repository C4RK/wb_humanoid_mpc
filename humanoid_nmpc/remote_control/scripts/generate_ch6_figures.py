#!/usr/bin/env python3
"""Generate all Chapter 6 data figures as vector PDFs in one consistent style.

This script supersedes the plotting parts of ``generate_formal_em_figures.py``,
``generate_g1_formal_figures.py`` (both Pillow raster output) and the two
Matplotlib plots of ``analyze_visual_truth_v02.py``.  The data loaders of the
first two scripts are reused unchanged so that the numbers stay identical to
the tables in the thesis; the visual-reference figures read the paired-sample
CSV written by ``analyze_visual_truth_v02.py``.

Figures are drawn at the final printed width (16 cm text width), so they must
be included with ``width=\\linewidth`` and are never rescaled.

Run with the Conda environment that has Matplotlib and SciPy, e.g.::

    ~/miniconda3/envs/unitree-rl/bin/python \
        humanoid_nmpc/remote_control/scripts/generate_ch6_figures.py
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.ticker import FuncFormatter, MaxNLocator  # noqa: E402

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import generate_formal_em_figures as em_figs  # noqa: E402
import generate_g1_formal_figures as g1_figs  # noqa: E402

REPO = SCRIPT_DIR.parents[2]
WORKSPACE = REPO.parents[1]
FIG_DIR = SCRIPT_DIR.parent / "docs" / "figures"

TEXT_WIDTH_IN = 16.0 / 2.54

# Okabe--Ito colour-blind safe palette.
C = {
    "blue": "#0072B2",
    "orange": "#E69F00",
    "verm": "#D55E00",
    "green": "#009E73",
    "purple": "#CC79A7",
    "sky": "#56B4E9",
    "black": "#000000",
    "grey": "#8C8C8C",
    "light": "#E6E6E6",
}
UPPER, FOREARM = C["blue"], C["verm"]
PROTOCOL_COLORS = {"R0": C["grey"], "R1": C["blue"], "R2": C["verm"]}
CONDITION_LABELS = {"R0": "Static hold", "R1": "Dynamic 5°/s", "R2": "Dynamic 8°/s"}
JOINT_NAMES = {
    "pitch": "Shoulder pitch",
    "roll": "Shoulder roll",
    "yaw": "Shoulder yaw",
    "elbow": "Elbow",
    "wrist": "Wrist roll",
}


def setup_style() -> None:
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "mathtext.fontset": "dejavusans",
            "font.size": 8,
            "axes.labelsize": 8,
            "axes.titlesize": 8.5,
            "axes.titleweight": "normal",
            "axes.titlelocation": "left",
            "axes.linewidth": 0.6,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.grid": True,
            "grid.color": "#DDDDDD",
            "grid.linewidth": 0.5,
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "xtick.major.width": 0.6,
            "ytick.major.width": 0.6,
            "legend.fontsize": 7.5,
            "legend.frameon": False,
            "lines.linewidth": 1.0,
            "pdf.fonttype": 42,
            "savefig.dpi": 300,
        }
    )


def save(fig: plt.Figure, stem: str, out_dir: Path) -> None:
    for suffix in ("pdf", "png"):
        fig.savefig(out_dir / f"{stem}.{suffix}", bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)
    print(out_dir / f"{stem}.pdf")


def break_gaps(t: np.ndarray, *ys: np.ndarray, max_gap: float):
    """Insert NaN where consecutive samples are further apart than max_gap."""
    idx = np.where(np.diff(t) > max_gap)[0] + 1
    out = [np.insert(t.astype(float), idx, np.nan)]
    out += [np.insert(y.astype(float), idx, np.nan) for y in ys]
    return out


# --------------------------------------------------------------------------
# 6.1 calibration quality
# --------------------------------------------------------------------------
def fig_calibration(formal_dir: Path, out_dir: Path) -> None:
    rows = em_figs.load_calibrations(formal_dir)
    sessions = [str(int(r["session"][1:])) for r in rows]  # repeat number 1..10
    x = np.arange(len(rows))
    w = 0.38

    fig, axes = plt.subplots(2, 2, figsize=(TEXT_WIDTH_IN, 4.6))

    def bars(ax, a, b, la, lb, ca, cb):
        ax.bar(x - w / 2, a, w, color=ca, label=la, zorder=3)
        ax.bar(x + w / 2, b, w, color=cb, label=lb, zorder=3)
        ax.set_xticks(x)
        ax.set_xticklabels(sessions, fontsize=7)
        ax.grid(axis="x", visible=False)

    def limit(ax, y, text, color, ha=None):
        ax.axhline(y, color=color, ls="--", lw=0.9, zorder=4, label=text)

    # (a) static noise
    ax = axes[0, 0]
    up = np.array([r["upper_static_position_rms_mm"] for r in rows])
    fo = np.array([r["forearm_static_position_rms_mm"] for r in rows])
    bars(ax, up, fo, "Upper arm", "Forearm", UPPER, FOREARM)
    limit(ax, 3.0, "3 mm advisory", C["black"], ha="left")
    for i in np.where(fo > 3.0)[0]:
        ax.annotate(
            f"{fo[i]:.2f}",
            (x[i] + w / 2, fo[i]),
            xytext=(0, 2),
            textcoords="offset points",
            ha="center",
            fontsize=6.5,
            color=FOREARM,
        )
    ax.set_ylim(0, 4.3)
    ax.set_ylabel("Static position RMS (mm)")
    ax.set_title("(a) Static position noise")
    ax.legend(loc="upper left", ncol=3, fontsize=6.8, columnspacing=1.0, handlelength=1.6)

    # (b) reference-direction residual
    ax = axes[0, 1]
    up = np.array([r["upper_reference_max_deg"] for r in rows])
    fo = np.array([r["forearm_reference_max_deg"] for r in rows])
    bars(ax, up, fo, "Upper arm", "Forearm", UPPER, FOREARM)
    limit(ax, 15.0, "upper-arm hard limit 15°", UPPER, ha="left")
    limit(ax, 20.0, "forearm robot-use limit 20°", FOREARM, ha="left")
    ax.set_ylim(0, 29)
    ax.set_ylabel("Max. reference residual (°)")
    ax.set_title("(b) Reference-direction residual")
    ax.legend(loc="upper left", ncol=2, fontsize=6.8, columnspacing=1.0, handlelength=1.6)

    # (c) affine position model
    ax = axes[1, 0]
    rms = np.array([r["position_model_rms_mm"] for r in rows])
    mx = np.array([r["position_model_max_mm"] for r in rows])
    bars(ax, rms, mx, "RMS", "Maximum", C["sky"], C["blue"])
    limit(ax, 35.0, "RMS limit 35 mm", C["sky"], ha="left")
    limit(ax, 65.0, "max. limit 65 mm", C["blue"], ha="left")
    ax.set_ylim(0, 92)
    ax.set_ylabel("Position model error (mm)")
    ax.set_title("(c) Upper-arm affine position model")
    ax.legend(loc="upper left", ncol=2, fontsize=6.8, columnspacing=1.0, handlelength=1.6)

    # (d) elbow reference fit
    ax = axes[1, 1]
    raw = np.array([r["elbow_raw_rms_deg"] for r in rows])
    cor = np.array([r["elbow_corrected_rms_deg"] for r in rows])
    bars(ax, raw, cor, "Before correction", "After correction", C["grey"], C["green"])
    ax.set_ylim(0, 20)
    ax.set_ylabel("Elbow reference RMS (°)")
    ax.set_title("(d) Elbow reference fit")
    ax.legend(loc="upper left", ncol=2, fontsize=6.8)

    fig.tight_layout(h_pad=1.2, w_pad=1.5)
    save(fig, "em_formal_calibration_quality", out_dir)


# --------------------------------------------------------------------------
# 6.2 visual held-out validation
# --------------------------------------------------------------------------
def load_visual(csv_path: Path) -> dict[str, np.ndarray]:
    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    data = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != "split"}
    data["fit"] = np.array([r["split"] == "fit" for r in rows])
    return data


def shade_fit_blocks(ax, t_end: float, label: bool = False) -> None:
    for k, start in enumerate(np.arange(0.0, t_end, 30.0)):
        ax.axvspan(
            start,
            min(start + 10.0, t_end),
            color=C["orange"],
            alpha=0.13,
            lw=0,
            zorder=0,
            label="Fit periods (excluded)" if (label and k == 0) else None,
        )


def clipped_pair(d: dict[str, np.ndarray]) -> np.ndarray:
    def at_limit(a):
        return (a <= 0.01) | (a >= 89.99)

    return at_limit(d["em_elbow_deg"]) & at_limit(d["visual_elbow_calibrated_deg"])


def fig_visual_elbow(d, em_log: Path, out_dir: Path) -> dict:
    t = d["em_time_s"]
    held = ~d["fit"]
    clip = clipped_pair(d)
    t_end = float(t.max()) + 2

    em = np.load(em_log)
    em_t = (em["stamp_ns"] - em["stamp_ns"][0]) * 1e-9
    em_elbow = np.degrees(em["corrected_elbow_angle_rad"])

    fig, (a0, a1) = plt.subplots(
        2, 1, figsize=(TEXT_WIDTH_IN, 3.9), sharex=True, gridspec_kw=dict(height_ratios=[1.35, 1])
    )
    shade_fit_blocks(a0, t_end, label=True)
    shade_fit_blocks(a1, t_end)
    a0.plot(em_t, em_elbow, color=C["black"], lw=0.9, label="EM (50 Hz)", zorder=3)
    tv, vv = break_gaps(t, d["visual_elbow_calibrated_deg"], max_gap=0.5)
    a0.plot(tv, vv, color=C["blue"], lw=0.9, label="Two-phone visual (5 Hz)", zorder=2)
    a0.set_ylabel("Elbow angle (°)")
    a0.set_ylim(-5, 125)
    a0.set_yticks([0, 30, 60, 90])
    a0.legend(loc="upper left", ncol=3)
    a0.set_title("(a) Elbow angle; visual gaps are left blank", fontweight="normal")

    a1.scatter(t[held & ~clip], d["elbow_abs_error_deg"][held & ~clip], s=2.5, color=C["green"],
               lw=0, label="Validation", zorder=3)
    a1.scatter(t[held & clip], d["elbow_abs_error_deg"][held & clip], s=2.5, color=C["grey"],
               lw=0, label="Validation, both at 0° or 90° limit", zorder=3)
    p95 = float(np.percentile(d["elbow_abs_error_deg"][held], 95))
    a1.axhline(p95, color=C["verm"], ls="--", lw=0.9)
    a1.text(62, p95 + 0.25, f"validation P95 = {p95:.2f}°", color=C["verm"], ha="left", va="bottom", fontsize=7,
            bbox=dict(fc="white", ec="none", pad=0.5))
    a1.set_ylabel("Abs. error (°)")
    a1.set_xlabel("EM time (s)")
    a1.set_ylim(-0.5, 13)
    a1.set_xlim(0, t_end)
    a1.legend(loc="upper left", ncol=2, markerscale=3)
    a1.set_title("(b) Absolute elbow error, validation samples", fontweight="normal")
    fig.tight_layout(h_pad=0.6)
    save(fig, "visual_truth_v02_elbow", out_dir)

    e = d["elbow_abs_error_deg"]
    rmse = lambda v: float(np.sqrt(np.mean(v**2)))  # noqa: E731
    return {
        "held_out": int(held.sum()),
        "both_clipped_fraction": float(np.mean(clip[held])),
        "rmse_all": rmse(e[held]),
        "p95_all": p95,
        "rmse_unclipped": rmse(e[held & ~clip]),
        "p95_unclipped": float(np.percentile(e[held & ~clip], 95)),
        "rmse_after_275s": rmse(e[held & (t > 275)]),
    }


def ecdf(v: np.ndarray):
    s = np.sort(v)
    return s, np.arange(1, len(s) + 1) / len(s)


def fig_visual_direction(d, out_dir: Path) -> None:
    t = d["em_time_s"]
    held = ~d["fit"]
    t_end = float(t.max()) + 2
    fig, (a0, a1) = plt.subplots(
        1, 2, figsize=(TEXT_WIDTH_IN, 2.5), gridspec_kw=dict(width_ratios=[3.0, 1.15])
    )
    shade_fit_blocks(a0, t_end, label=True)
    a0.scatter(t[held], d["upper_direction_error_deg"][held], s=2.5, lw=0, color=UPPER,
               label="Upper arm", zorder=3)
    a0.scatter(t[held], d["forearm_direction_error_deg"][held], s=2.5, lw=0, color=FOREARM,
               label="Forearm", zorder=3)
    a0.set_xlim(0, t_end)
    a0.set_ylim(0, 37)
    a0.set_xlabel("EM time (s)")
    a0.set_ylabel("Direction error (°)")
    a0.legend(loc="upper right", ncol=3, markerscale=3)
    a0.set_title("(a) Validation samples over time", fontweight="normal")

    for key, col, name in (
        ("upper_direction_error_deg", UPPER, "Upper arm"),
        ("forearm_direction_error_deg", FOREARM, "Forearm"),
    ):
        v = d[key][held]
        s, p = ecdf(v)
        a1.plot(s, p * 100, color=col, lw=1.2, label=name)
        for q, mk in ((50, "o"), (95, "s")):
            val = np.percentile(v, q)
            a1.plot(val, q, mk, ms=3.2, color=col, zorder=4)
    a1.axhline(50, color=C["grey"], lw=0.5, ls=":")
    a1.axhline(95, color=C["grey"], lw=0.5, ls=":")
    a1.set_xlim(0, 32)
    a1.set_ylim(0, 101)
    a1.set_yticks([0, 25, 50, 75, 95])
    a1.set_xlabel("Direction error (°)")
    a1.set_ylabel("Cumulative (%)")
    a1.set_title("(b) ECDF", fontweight="normal")
    a1.text(31, 52, "median", fontsize=6.5, color=C["grey"], ha="right", va="bottom")
    a1.text(31, 89, "P95", fontsize=6.5, color=C["grey"], ha="right", va="top")
    fig.tight_layout(w_pad=1.2)
    save(fig, "visual_truth_v02_direction_error", out_dir)


def fig_bland_altman(d, out_dir: Path) -> dict:
    held = ~d["fit"]
    clip = clipped_pair(d)
    em = d["em_elbow_deg"][held]
    vis = d["visual_elbow_calibrated_deg"][held]
    c = clip[held]
    diff = em - vis
    mean = 0.5 * (em + vis)
    bias = float(diff.mean())
    sd = float(diff.std(ddof=1))
    lo, hi = bias - 1.96 * sd, bias + 1.96 * sd

    fig, (a0, a1) = plt.subplots(1, 2, figsize=(TEXT_WIDTH_IN, 2.75),
                                 gridspec_kw=dict(width_ratios=[1, 1.45]))
    a0.plot([0, 90], [0, 90], color=C["black"], lw=0.7, ls="--", zorder=2)
    a0.scatter(vis[~c], em[~c], s=3, lw=0, color=C["green"], alpha=0.7, zorder=3)
    a0.scatter(vis[c], em[c], s=3, lw=0, color=C["grey"], alpha=0.7, zorder=3)
    a0.set_xlim(-3, 93)
    a0.set_ylim(-3, 93)
    a0.set_xticks([0, 30, 60, 90])
    a0.set_yticks([0, 30, 60, 90])
    a0.set_aspect("equal")
    a0.set_xlabel("Visual elbow angle (°)")
    a0.set_ylabel("EM elbow angle (°)")
    a0.set_title("(a) Agreement", fontweight="normal")

    a1.scatter(mean[~c], diff[~c], s=3, lw=0, color=C["green"], alpha=0.7, zorder=3,
               label="Validation")
    a1.scatter(mean[c], diff[c], s=3, lw=0, color=C["grey"], alpha=0.7, zorder=3,
               label=f"Both at 0°/90° limit (n = {int(c.sum())})")
    a1.axhline(bias, color=C["black"], lw=0.9)
    for y in (lo, hi):
        a1.axhline(y, color=C["verm"], lw=0.9, ls="--")
    tr = a1.get_yaxis_transform()
    a1.text(1.01, bias, f"bias\n{bias:+.2f}°", transform=tr, fontsize=6.8, va="center")
    a1.text(1.01, hi, f"+1.96 SD\n{hi:+.2f}°", transform=tr, fontsize=6.8, va="center", color=C["verm"])
    a1.text(1.01, lo, f"−1.96 SD\n{lo:+.2f}°", transform=tr, fontsize=6.8, va="center", color=C["verm"])
    a1.set_xlim(-3, 93)
    a1.set_xticks([0, 30, 60, 90])
    a1.set_ylim(-14, 14)
    a1.set_xlabel("Mean of EM and visual (°)")
    a1.set_ylabel("EM − visual (°)")
    a1.set_title("(b) Bland–Altman", fontweight="normal")
    a1.legend(loc="upper left", markerscale=3, ncol=2)
    fig.tight_layout(w_pad=1.5)
    save(fig, "visual_truth_v02_bland_altman", out_dir)
    return {"bias": bias, "sd": sd, "loa_low": lo, "loa_high": hi}


# --------------------------------------------------------------------------
# 6.3 collision guard
# --------------------------------------------------------------------------
def fig_collision(formal_dir: Path, out_dir: Path) -> dict:
    path = sorted((formal_dir / "S06" / "collision_guard_on").glob("dual_retargeting_*.npz"))[0]
    with np.load(path, allow_pickle=False) as data:
        t = (data["stamp_ns"] - data["stamp_ns"][0]) * 1e-9
        raw = 1000.0 * data["collision_raw_clearance_m"]
        safe = 1000.0 * data["collision_safe_clearance_m"]
        adj = np.degrees(data["collision_roll_adjustment_rad"])
        margin = 1000.0 * float(data["torso_collision_margin_m"])

    gap_idx = np.where(np.diff(t) > 0.1)[0]
    gaps = [(t[i], t[i + 1]) for i in gap_idx]

    fig, (a0, a1) = plt.subplots(2, 1, figsize=(TEXT_WIDTH_IN, 3.9), sharex=True,
                                 gridspec_kw=dict(height_ratios=[1.4, 1]))
    for ax in (a0, a1):
        for k, (g0, g1) in enumerate(gaps):
            ax.axvspan(g0, g1, color=C["grey"], alpha=0.35, lw=0, zorder=0,
                       label="Recording gap" if k == 0 else None)
    tb, rb, sb, ab = break_gaps(t, raw, safe, adj, max_gap=0.1)
    a0.axhline(margin, color=C["black"], lw=0.7, ls=(0, (4, 3)), zorder=2,
               label=f"{margin:.0f} mm margin")
    a0.plot(tb, rb, color=C["verm"], lw=0.8, zorder=3, label="Before guard")
    a0.plot(tb, sb, color=C["blue"], lw=1.1, zorder=4, label="After guard")
    k = int(np.argmin(raw))
    a0.annotate(f"min {raw[k]:.1f} mm", (t[k], raw[k]), xytext=(14, 6), textcoords="offset points",
                fontsize=6.8, color=C["verm"], va="center",
                arrowprops=dict(arrowstyle="-", lw=0.6, color=C["verm"]))
    a0.set_ylim(-10, 155)
    a0.set_ylabel("Min. torso clearance (mm)")
    a0.legend(loc="upper left", ncol=4)
    a0.set_title("(a) Clearance of the same target frame before and after the guard",
                 fontweight="normal")

    a1.plot(tb, ab, color=C["purple"], lw=0.9, zorder=3)
    spikes = np.where(adj > 5.0)[0]
    for i in spikes:
        a1.plot(t[i], adj[i], "v", ms=3.5, color=C["black"], zorder=4)
    a1.set_ylim(-0.5, 16)
    a1.set_ylabel("Shoulder-roll\ncorrection (°)")
    a1.set_xlabel("Time (s)")
    a1.set_xlim(0, t[-1])
    a1.legend(handles=[Line2D([], [], marker="v", ls="", ms=3.5, color=C["black"],
                              label="correction > 5°")],
              loc="upper left")
    a1.set_title("(b) Guard intervention", fontweight="normal")
    fig.tight_layout(h_pad=0.6)
    save(fig, "collision_guard_clearance", out_dir)

    after_gap = []
    for i in spikes:
        prev = [g1 for (_, g1) in gaps if g1 <= t[i]]
        after_gap.append(float(t[i] - max(prev)) if prev else float("nan"))
    return {"gaps": [(round(a, 2), round(b - a, 2)) for a, b in gaps],
            "spike_times": [round(float(t[i]), 2) for i in spikes],
            "spike_delay_after_gap_s": [round(v, 2) for v in after_gap]}


# --------------------------------------------------------------------------
# 6.4 G1 execution
# --------------------------------------------------------------------------
def fig_g1_summary(groups, out_dir: Path) -> dict:
    joints = g1_figs.JOINTS
    x = np.arange(len(joints))
    w = 0.26
    fig, axes = plt.subplots(1, 3, figsize=(TEXT_WIDTH_IN, 2.55), sharey=False)
    stats = {}
    for p_i, (protocol, trials) in enumerate(groups.items()):
        rmse = np.array([[tr.rmse(j) for j in joints] for tr in trials])
        p95 = np.array([[tr.p95(j) for j in joints] for tr in trials])
        bias = np.array([[np.mean(tr.errors_deg(j)) for j in joints] for tr in trials])
        stats[protocol] = {"bias_mean": bias.mean(0).round(2).tolist(),
                           "bias_share_of_mse": ((bias**2).mean(0) / (rmse**2).mean(0)).round(2).tolist()}
        for ax, m in zip(axes, (rmse, p95, bias)):
            ax.bar(x + (p_i - 1) * w, m.mean(0), w, yerr=m.std(0, ddof=1),
                   color=PROTOCOL_COLORS[protocol], label=CONDITION_LABELS[protocol],
                   error_kw=dict(lw=0.6, capsize=1.5, capthick=0.6), zorder=3)
    titles = ("(a) RMSE", "(b) P95 absolute error", "(c) Mean signed error")
    for ax, title in zip(axes, titles):
        ax.set_xticks(x)
        ax.set_xticklabels(["Sh. pitch", "Sh. roll", "Sh. yaw", "Elbow", "Wrist"],
                           rotation=35, ha="right", fontsize=7)
        ax.grid(axis="x", visible=False)
        ax.set_title(title, fontweight="normal")
    axes[0].set_ylim(0, 2.5)
    axes[1].set_ylim(0, 2.5)
    axes[0].set_ylabel("Error (°)")
    axes[2].axhline(0, color=C["black"], lw=0.6)
    axes[2].set_ylim(-2.2, 1.5)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.06))
    fig.tight_layout(w_pad=1.0)
    save(fig, "g1_formal_error_summary", out_dir)
    return stats


def fig_g1_timeseries(groups, out_dir: Path) -> None:
    joints = g1_figs.JOINTS
    reps = {p: g1_figs.representative_trial(groups[p]) for p in ("R1", "R2")}
    fig = plt.figure(figsize=(TEXT_WIDTH_IN, 8.4))
    outer = fig.add_gridspec(len(joints), 2, hspace=0.30, wspace=0.18)
    for col, (protocol, tr) in enumerate(reps.items()):
        t = np.array(tr.time_s)
        for row, j in enumerate(joints):
            inner = outer[row, col].subgridspec(2, 1, height_ratios=[2.3, 1], hspace=0.22)
            ax = fig.add_subplot(inner[0])
            ae = fig.add_subplot(inner[1], sharex=ax)
            c = np.array(tr.command_deg[j])
            a = np.array(tr.actual_deg[j])
            ax.plot(t, c, color=C["blue"], lw=0.9, label="Safe command")
            ax.plot(t, a, color=C["verm"], lw=0.7, label="Encoder")
            ae.plot(t, c - a, color=C["black"], lw=0.5)
            ae.axhline(0, color=C["grey"], lw=0.5)
            lo, hi = min(c.min(), a.min()), max(c.max(), a.max())
            pad = 0.12 * (hi - lo) + 1.0
            ax.set_ylim(lo - pad, hi + pad)
            ax.yaxis.set_major_locator(MaxNLocator(nbins=3, prune="lower"))
            ae.set_ylim(-3.5, 3.5)
            ae.set_yticks([-3, 0, 3])
            ax.tick_params(labelbottom=False)
            ae.tick_params(labelbottom=(row == len(joints) - 1))
            ax.set_xlim(0, t[-1])
            if col == 0:
                ax.set_ylabel(f"{JOINT_NAMES[j]}\n(°)", fontsize=7.5)
                ae.set_ylabel("err.", fontsize=7)
            if row == 0:
                ax.set_title(CONDITION_LABELS[protocol] + f" (repeat {tr.repeat})",
                             fontweight="normal")
            if row == len(joints) - 1:
                ae.set_xlabel("Tracking time (s)")
    handles = [Line2D([], [], color=C["blue"], lw=1.2, label="Bridge command $q_d$"),
               Line2D([], [], color=C["verm"], lw=1.2, label="Encoder $q_{\\mathrm{act}}$"),
               Line2D([], [], color=C["black"], lw=0.8, label="Error $q_d-q_{\\mathrm{act}}$ (lower strip)")]
    fig.legend(handles=handles, loc="upper center", ncol=3, bbox_to_anchor=(0.5, 0.935))
    save(fig, "g1_formal_tracking_timeseries", out_dir)


def fig_target_age(groups, out_dir: Path) -> dict:
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(TEXT_WIDTH_IN, 2.6))
    info = {}
    for protocol, trials in groups.items():
        age = np.concatenate([np.array(tr.target_age_ms) for tr in trials])
        s, p = ecdf(age)
        col = PROTOCOL_COLORS[protocol]
        p95 = float(np.percentile(age, 95))
        frac = float(np.mean(age > 250.0))
        label = f"{CONDITION_LABELS[protocol]} (P95 {p95:.2f} ms)"
        a0.plot(s, 100 * p, color=col, lw=1.1, label=label)
        surv = 1.0 - p + 1.0 / len(s)
        a1.plot(s, 100 * surv, color=col, lw=1.1)
        info[protocol] = {
            "p95": p95,
            "frac_gt250": frac,
            "frac_15_30ms": float(np.mean((age > 15) & (age < 30))),
            "per_trial_frac_15_30ms": [round(float(np.mean((np.array(tr.target_age_ms) > 15)
                                                            & (np.array(tr.target_age_ms) < 30))), 4)
                                       for tr in trials],
            "median": float(np.median(age)),
            "max": float(age.max()),
        }
    a0.set_xscale("log")
    a0.set_xlim(0.3, 1000)
    a0.set_ylim(0, 101)
    a0.set_xlabel("UDP target age (ms)")
    a0.set_ylabel("Cumulative (%)")
    a0.set_title("(a) Empirical CDF", fontweight="normal")
    a0.legend(loc="lower right", fontsize=6.8, handlelength=1.4, bbox_to_anchor=(1.0, 0.08))
    a1.set_xscale("log")
    a1.set_yscale("log")
    a1.set_xlim(0.3, 1000)
    a1.set_ylim(5e-3, 120)
    a1.axvline(20.0, color=C["grey"], lw=0.7, ls="--")
    a1.text(20.0 * 0.88, 60, "20 ms\n(one 50 Hz cycle)", fontsize=6.5, ha="right", va="top")
    for v, txt in ((250.0, "250"), (750.0, "750 stop")):
        a1.axvline(v, color=C["black"], lw=0.7, ls="--")
        a1.text(v, 135, txt, fontsize=6.5, ha="center", va="bottom", clip_on=False)
    fmt = FuncFormatter(lambda v, _: f"{v:g}")
    for ax in (a0, a1):
        ax.xaxis.set_major_formatter(fmt)
    a1.set_yticks([0.01, 0.1, 1, 10, 100])
    a1.set_yticklabels(["0.01", "0.1", "1", "10", "100"])
    a1.set_xlabel("UDP target age (ms)")
    a1.set_ylabel("Exceedance 1 − CDF (%)")
    a1.set_title("(b) Tail on log–log axes", fontweight="normal")
    fig.tight_layout(w_pad=1.5)
    save(fig, "g1_formal_target_age_cdf", out_dir)
    return info


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--formal-em-dir", type=Path,
                        default=WORKSPACE / "calibration_logs" / "formal_em")
    parser.add_argument("--g1-log-dir", type=Path, default=REPO / "calibration_logs")
    parser.add_argument("--visual-csv", type=Path,
                        default=FIG_DIR / "visual_truth_v02_paired_samples.csv")
    parser.add_argument("--visual-em-log", type=Path,
                        default=WORKSPACE / "calibration_logs" / "visual_truth" / "V01"
                        / "evaluation" / "dual_retargeting_20261112T232317Z.npz")
    parser.add_argument("--output-dir", type=Path, default=FIG_DIR)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    setup_style()

    fig_calibration(args.formal_em_dir, args.output_dir)
    visual = load_visual(args.visual_csv)
    summary = {"visual_elbow": fig_visual_elbow(visual, args.visual_em_log, args.output_dir)}
    fig_visual_direction(visual, args.output_dir)
    summary["bland_altman_elbow"] = fig_bland_altman(visual, args.output_dir)
    summary["collision"] = fig_collision(args.formal_em_dir, args.output_dir)
    groups = g1_figs.load_trials(args.g1_log_dir)
    summary["g1_bias"] = fig_g1_summary(groups, args.output_dir)
    fig_g1_timeseries(groups, args.output_dir)
    summary["target_age"] = fig_target_age(groups, args.output_dir)

    out = args.output_dir / "ch6_figure_summary.json"
    out.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
