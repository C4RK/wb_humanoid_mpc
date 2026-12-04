#!/usr/bin/env python3
"""Thesis chapter 4 data figures from one formal calibration session (vector PDF).

  ch4_affine_fit_example.pdf   (a) upper-arm receiver positions, fitted affine
                               ellipsoid and model points; (b) per-pose residual
  ch4_twist_axis_example.pdf   (a) R_i a_t clustered on the unit sphere vs. a
                               perpendicular local axis sweeping an arc;
                               (b) axial rotation and axis deviation over time

All fits call the project's own kinematics module, so the figures reproduce the
numbers stored in the calibration YAML exactly.

Usage (needs matplotlib, e.g. the unitree-rl conda env):
  python scripts/generate_ch4_calibration_figures.py [--session S05]
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.ticker
import numpy as np
import yaml
from matplotlib import font_manager

PKG_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG_ROOT))
from remote_control import dual_retargeting_kinematics as K  # noqa: E402

FORMAL_DIR = Path.home() / "humanoid_mpc_ws" / "calibration_logs" / "formal_em"
OUT_DIR = PKG_ROOT / "docs" / "figures"

POSE_ORDER = ["down", "forward_30", "forward_60", "forward", "sideways",
              "straight_down", "straight_forward"]
POSE_TEX = ["Down", "Forward_30", "Forward_60", "Forward", "Sideways",
            "Straight_down", "Straight_forward"]
POSE_COLORS = ["#4c72b0", "#64b5cd", "#55a868", "#8172b2", "#c44e52",
               "#dd8452", "#937860"]


def _noto_serif_sc() -> Path | None:
    """Extract the Simplified-Chinese face of Noto Serif CJK into ~/.cache once.

    matplotlib 3.7 only reads the first (JP) face of a .ttc collection.
    """
    cached = Path.home() / ".cache" / "thesis_fonts" / "NotoSerifCJKsc-Regular.otf"
    if cached.exists():
        return cached
    ttc = Path("/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc")
    if not ttc.exists():
        return None
    from fontTools.ttLib import TTCollection
    for face in TTCollection(str(ttc)).fonts:
        if face["name"].getDebugName(1) == "Noto Serif CJK SC":
            cached.parent.mkdir(parents=True, exist_ok=True)
            face.save(str(cached))
            return cached
    return None


def setup_fonts() -> None:
    """English labels in the same sans-serif style as the Chapter 5/6 figures."""
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "mathtext.fontset": "dejavusans",
        "font.size": 8.5,
        "axes.titlesize": 9,
        "pdf.fonttype": 42,
    })


def load_session(session: str):
    data = np.load(FORMAL_DIR / session / f"dual_reference_{session}.npz")
    cal = yaml.safe_load(
        (FORMAL_DIR / session / f"wmet_dual_calibration_{session}.yaml").read_text()
    )["calibration"]
    return data, cal


def affine_figure(data, cal, session: str) -> None:
    positions = data["upper_positions_m"]
    labels = list(data["labels"])
    targets = np.einsum("nij,j->ni", data["target_upper_rotations"], [0.0, 0.0, -1.0])
    fit = K.fit_affine_position_direction_calibration(positions, targets)
    centre, body_to_tx = fit.centre_tx_m, fit.body_to_tx_matrix_m   # p = c + u @ body_to_tx
    stored = np.asarray(cal["upper_position_body_to_tx_matrix_m"])
    assert np.allclose(stored, body_to_tx, atol=1e-6), "fit does not match YAML"
    model = centre + targets @ body_to_tx
    residual_mm = fit.position_errors_m * 1000.0
    rms_mm = float(np.sqrt(np.mean(residual_mm ** 2)))

    # Rotate the transmitter-frame data into body orientation for display. The linear part of
    # the model is A = body_to_tx^T (u -> A u); its rotation factor (polar decomposition) is the
    # estimated transmitter-to-body alignment. The transmitter lies flat on the chest, so z_T is
    # roughly body-forward; plotting raw z_T as "up" would mislead the reader.
    lin = body_to_tx.T
    u_s, _, vt = np.linalg.svd(lin)
    rot = u_s @ vt
    if np.linalg.det(rot) < 0:
        u_s[:, -1] *= -1.0
        rot = u_s @ vt
    def to_body(points_tx):
        return (points_tx - centre) @ rot * 1000.0     # rows: R^T (p - c), in mm

    fig = plt.figure(figsize=(6.3, 2.75))
    t_c = np.linspace(0.0, 2.0 * np.pi, 361)
    pb_all, mb_all = to_body(positions), to_body(model)
    views = [("(a) Side view", 0, "Forward (mm)",
              np.stack([np.cos(t_c), np.zeros_like(t_c), np.sin(t_c)], -1)),
             ("(b) Front view", 1, "Left (mm)",
              np.stack([np.zeros_like(t_c), np.cos(t_c), np.sin(t_c)], -1))]
    for v, (title, h, xlabel, section) in enumerate(views):
        ax = fig.add_subplot(1, 3, v + 1)
        curve = (section @ lin.T) @ rot * 1000.0
        ax.plot(curve[:, h], curve[:, 2], color="#9aa5b1", linewidth=0.8)
        for label, colour, tex in zip(POSE_ORDER, POSE_COLORS, POSE_TEX):
            idx = [i for i, l in enumerate(labels) if l == label]
            pb, mb = pb_all[idx], mb_all[idx]
            for a, b in zip(pb, mb):
                ax.plot([a[h], b[h]], [a[2], b[2]], color=colour, linewidth=0.7)
            ax.scatter(pb[:, h], pb[:, 2], s=10, color=colour, zorder=3, label=tex)
            ax.scatter(mb[:1, h], mb[:1, 2], s=26, marker="x", color="black",
                       linewidths=0.9, zorder=4)
        ax.scatter([0.0], [0.0], s=36, marker="+", color="black", zorder=4)
        ax.text(16.0, 16.0, r"$\hat{\mathbf{c}}$", fontsize=8)
        ax.set_aspect("equal")
        ax.set_xlabel(xlabel, fontsize=7.5)
        if v == 0:
            ax.set_ylabel("Up (mm)", fontsize=7.5)
        ax.tick_params(labelsize=6.5)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_title(title, fontsize=8.5, pad=3)
    handles, texts = ax.get_legend_handles_labels()
    fig.legend(handles, texts, loc="lower center", bbox_to_anchor=(0.36, -0.06), ncol=7,
               fontsize=6.5, frameon=False, handletextpad=0.1, columnspacing=0.8)

    ax2 = fig.add_subplot(1, 3, 3)
    for k, (label, colour) in enumerate(zip(POSE_ORDER, POSE_COLORS)):
        r = residual_mm[[i for i, l in enumerate(labels) if l == label]]
        ax2.bar(k, r.mean(), color=colour, alpha=0.75, width=0.65)
        ax2.scatter(np.full(len(r), k) + np.linspace(-0.12, 0.12, len(r)), r,
                    s=8, color="black", zorder=3)
    ax2.axhline(rms_mm, color="#c44e52", linestyle="--", linewidth=0.9)
    ax2.text(1.5, rms_mm - 0.8, f"RMS = {rms_mm:.1f} mm", ha="center", va="top",
             color="#c44e52", fontsize=7.5)
    ax2.set_xticks(range(len(POSE_TEX)))
    ax2.set_xticklabels(POSE_TEX, rotation=60, fontsize=6.5)
    ax2.set_ylabel("Residual (mm)", fontsize=7.5)
    ax2.tick_params(axis="y", labelsize=6.5)
    ax2.set_ylim(0, max(residual_mm.max() * 1.18, rms_mm + 6))
    ax2.set_title("(c) Residual per pose", fontsize=8.5, pad=3)
    ax2.spines[["top", "right"]].set_visible(False)

    fig.subplots_adjust(left=0.08, right=0.99, bottom=0.24, top=0.9, wspace=0.35)
    fig.savefig(OUT_DIR / "ch4_affine_fit_example.pdf", bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)
    print(f"[{session}] affine: RMS {rms_mm:.2f} mm, max {residual_mm.max():.2f} mm, "
          f"kappa {fit.condition_number:.3f}")


def twist_figure(data, cal, session: str) -> None:
    rotations = K.apply_rotation_convention(
        data["twist_forearm_rotations_reported"], cal["rotation_convention"])
    result = K.estimate_local_rotation_axis(rotations)
    axis = result.axis_local
    assert np.allclose(axis, cal["forearm_axis_local"], atol=1e-6), "axis does not match YAML"

    directions = np.einsum("nij,j->ni", rotations, axis)
    d_t = directions.mean(0)
    d_t /= np.linalg.norm(d_t)
    deviation = np.degrees(np.arccos(np.clip(directions @ d_t, -1.0, 1.0)))
    # a receiver-local axis perpendicular to a_t sweeps an arc around d_t
    helper = np.eye(3)[int(np.argmin(np.abs(axis)))]
    perp = np.cross(axis, helper)
    perp /= np.linalg.norm(perp)
    sweep = np.einsum("nij,j->ni", rotations, perp)
    # axial rotation relative to the first sample (twist about a_t)
    rel = np.einsum("ji,njk->nik", rotations[0], rotations)
    rotvec = np.array([K.rotation_vector(r) for r in rel])
    axial = np.degrees(np.unwrap(rotvec @ axis))
    axial -= np.median(axial)
    t = np.arange(len(rotations)) / 50.0

    fig = plt.figure(figsize=(6.3, 2.9))
    ax = fig.add_subplot(1, 2, 1)
    # look along d_t: project unit directions onto the plane perpendicular to d_t
    e1 = sweep.mean(0) - (sweep.mean(0) @ d_t) * d_t
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(d_t, e1)
    ang = np.linspace(0.0, 2.0 * np.pi, 361)
    ax.plot(np.cos(ang), np.sin(ang), color="#c9ced6", linewidth=0.6)
    r_lim = np.sin(np.radians(15.0))
    ax.plot(r_lim * np.cos(ang), r_lim * np.sin(ang), color="#c44e52", linewidth=0.6,
            linestyle="--")
    ax.text(0.0, -r_lim - 0.04, "15° limit", fontsize=6.5, color="#c44e52",
            ha="center", va="top")
    ax.scatter(directions @ e1, directions @ e2, s=4, color="#c44e52", zorder=3,
               label=r"Axis $\mathbf{a}_t$: stays near the centre")
    ax.scatter(sweep @ e1, sweep @ e2, s=3, color="#4c72b0", zorder=3,
               label=r"Perpendicular axis $\mathbf{b}$: sweeps an arc")
    ax.plot(0.0, 0.0, "k+", markersize=6, zorder=4)
    ax.text(0.55, 0.0, f"{result.motion_range_deg:.0f}° turn", fontsize=7,
            color="#4c72b0", ha="center", va="center")
    ax.set_aspect("equal")
    ax.set_xlim(-1.12, 1.12)
    ax.set_ylim(-1.12, 1.12)
    ax.set_axis_off()
    ax.set_title("(a) View along the forearm axis", pad=2)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.02), fontsize=6.5,
              frameon=False, markerscale=2.5, handletextpad=0.2)

    ax2 = fig.add_subplot(1, 2, 2)
    ax2.plot(t, axial, color="#4c72b0", linewidth=1.0, label="Forearm rotation about $\\mathbf{a}_t$")
    ax2.plot(t, deviation, color="#c44e52", linewidth=1.0,
             label="Deviation of $\\mathbf{a}_t$ from its mean direction")
    ax2.axhline(0, color="black", linewidth=0.4)
    # mark the largest single-frame jump of the raw stream (kept, not filtered)
    steps = np.array([np.linalg.norm(K.rotation_vector(rotations[i].T @ rotations[i + 1]))
                      for i in range(len(rotations) - 1)])
    j = int(np.argmax(steps))
    if np.degrees(steps[j]) > 5.0:
        ax2.annotate(f"single-frame jump in raw data: {np.degrees(steps[j]):.0f}°",
                     xy=(t[j + 1], axial[j + 1]), xytext=(t[j + 1] + 0.6, axial[j + 1] - 14),
                     fontsize=6.5, arrowprops=dict(arrowstyle="->", linewidth=0.6))
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Angle (°)")
    ax2.set_title(f"(b) Range {result.motion_range_deg:.0f}°, "
                  f"axis-fit RMS {result.rms_error_deg:.1f}°")
    ax2.legend(fontsize=6.5, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2)
    ax2.spines[["top", "right"]].set_visible(False)

    fig.subplots_adjust(left=0.0, right=0.98, bottom=0.17, top=0.9, wspace=0.22)
    fig.savefig(OUT_DIR / "ch4_twist_axis_example.pdf", bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)
    print(f"[{session}] twist: range {result.motion_range_deg:.1f} deg, "
          f"axis RMS {result.rms_error_deg:.2f} deg, convention {cal['rotation_convention']}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--session", default="S05")
    args = parser.parse_args()
    setup_fonts()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    data, cal = load_session(args.session)
    affine_figure(data, cal, args.session)
    twist_figure(data, cal, args.session)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
