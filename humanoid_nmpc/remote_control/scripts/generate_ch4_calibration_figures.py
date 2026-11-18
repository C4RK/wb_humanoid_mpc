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
POSE_TEX = ["DOWN", "FWD30", "FWD60", "FWD", "SIDE", "S_DOWN", "S_FWD"]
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
    family = "DejaVu Sans"
    font = _noto_serif_sc()
    if font is not None:
        font_manager.fontManager.addfont(str(font))
        family = font_manager.FontProperties(fname=str(font)).get_name()
    plt.rcParams.update({
        "font.family": [family],
        # mixed CJK / math labels: text outside $...$ is set in mathtext's rm font
        "mathtext.fontset": "custom",
        "mathtext.rm": family,
        "mathtext.it": "DejaVu Serif:italic",
        "mathtext.bf": "DejaVu Serif:bold:italic",
        "axes.unicode_minus": False,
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

    fig = plt.figure(figsize=(6.3, 2.75))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    # ellipsoid = image of the unit sphere
    th, ph = np.meshgrid(np.linspace(0, np.pi, 19), np.linspace(0, 2 * np.pi, 37))
    sphere = np.stack([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)], -1)
    ell = (centre + sphere @ body_to_tx) * 1000.0
    ax.plot_wireframe(ell[..., 0], ell[..., 1], ell[..., 2], color="#9aa5b1",
                      linewidth=0.3, alpha=0.55)
    for label, colour, tex in zip(POSE_ORDER, POSE_COLORS, POSE_TEX):
        idx = [i for i, l in enumerate(labels) if l == label]
        p, m = positions[idx] * 1000.0, model[idx] * 1000.0
        ax.scatter(*p.T, s=10, color=colour, depthshade=False, label=tex)
        ax.scatter(*m[:1].T, s=26, marker="x", color="black", linewidths=0.8,
                   depthshade=False)
        for a, b in zip(p, m):
            ax.plot(*np.stack([a, b]).T, color=colour, linewidth=0.7)
    c_mm = centre * 1000.0
    ax.scatter(*c_mm, s=18, marker="+", color="black", depthshade=False)
    ax.text(*c_mm, r"  $\hat{\mathbf{c}}$", fontsize=8)
    ax.set_proj_type("ortho")
    ax.view_init(elev=22, azim=-60)
    ax.set_xlabel(r"$x_T$ / mm", labelpad=-6)
    ax.set_ylabel(r"$y_T$ / mm", labelpad=-6)
    ax.set_zlabel(r"$z_T$ / mm", labelpad=-7)
    ax.tick_params(labelsize=6, pad=-2)
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_major_locator(matplotlib.ticker.MaxNLocator(3))
    ax.set_box_aspect(np.ptp(ell.reshape(-1, 3), axis=0))
    ax.set_title("(a) 实测位置、拟合椭球与模型点（×）", pad=0)
    ax.legend(loc="upper left", bbox_to_anchor=(-0.08, 1.0), fontsize=6,
              frameon=False, handletextpad=0.1, borderaxespad=0)

    ax2 = fig.add_subplot(1, 2, 2)
    for k, (label, colour) in enumerate(zip(POSE_ORDER, POSE_COLORS)):
        r = residual_mm[[i for i, l in enumerate(labels) if l == label]]
        ax2.bar(k, r.mean(), color=colour, alpha=0.75, width=0.65)
        ax2.scatter(np.full(len(r), k) + np.linspace(-0.12, 0.12, len(r)), r,
                    s=8, color="black", zorder=3)
    ax2.axhline(rms_mm, color="#c44e52", linestyle="--", linewidth=0.9)
    ax2.text(1.5, rms_mm + 0.8, f"RMS = {rms_mm:.1f} mm", ha="center",
             color="#c44e52", fontsize=7.5)
    ax2.set_xticks(range(len(POSE_TEX)))
    ax2.set_xticklabels(POSE_TEX, rotation=35, fontsize=7)
    ax2.set_ylabel("参考拟合残差 / mm")
    ax2.set_ylim(0, max(residual_mm.max() * 1.18, rms_mm + 6))
    ax2.set_title(rf"(b) 各姿势残差（$\kappa$ = {fit.condition_number:.2f}）")
    ax2.spines[["top", "right"]].set_visible(False)

    fig.subplots_adjust(left=0.0, right=0.98, bottom=0.2, top=0.9, wspace=0.18)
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

    fig = plt.figure(figsize=(6.3, 2.7))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 37), np.linspace(0, np.pi, 19))
    ax.plot_wireframe(np.cos(u) * np.sin(v), np.sin(u) * np.sin(v), np.cos(v),
                      color="#c9ced6", linewidth=0.3)
    ax.scatter(*directions.T, s=4, color="#c44e52", depthshade=False,
               label=r"${}^{T}\mathbf{R}_{F,i}\,\mathbf{a}_t$（聚集）")
    ax.scatter(*sweep.T, s=2, color="#4c72b0", depthshade=False,
               label=r"${}^{T}\mathbf{R}_{F,i}\,\mathbf{b}$，$\mathbf{b}\perp\mathbf{a}_t$（扫过圆弧）")
    ax.quiver(0, 0, 0, *d_t, color="black", linewidth=1.2, arrow_length_ratio=0.12)
    ax.text(*(d_t * 1.15), r"$\mathbf{d}_t$", fontsize=9)
    ax.set_proj_type("ortho")
    ax.set_box_aspect((1, 1, 1))
    elev = np.degrees(np.arcsin(d_t[2]))
    azim = np.degrees(np.arctan2(d_t[1], d_t[0])) + 60
    ax.view_init(elev=elev + 20, azim=azim)
    ax.set_axis_off()
    ax.set_title("(a) 发射器坐标系中的单位方向", pad=0)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, -0.12), fontsize=6.5,
              frameon=False, markerscale=3, handletextpad=0.2)

    ax2 = fig.add_subplot(1, 2, 2)
    ax2.plot(t, axial, color="#4c72b0", linewidth=1.0, label="绕 $\\mathbf{a}_t$ 的转角")
    ax2.plot(t, deviation, color="#c44e52", linewidth=1.0,
             label=r"${}^{T}\mathbf{R}_{F,i}\mathbf{a}_t$ 与 $\mathbf{d}_t$ 的偏差")
    ax2.axhline(0, color="black", linewidth=0.4)
    # mark the largest single-frame jump of the raw stream (kept, not filtered)
    steps = np.array([np.linalg.norm(K.rotation_vector(rotations[i].T @ rotations[i + 1]))
                      for i in range(len(rotations) - 1)])
    j = int(np.argmax(steps))
    if np.degrees(steps[j]) > 5.0:
        ax2.annotate(f"原始数据单帧跳变 {np.degrees(steps[j]):.0f}°",
                     xy=(t[j + 1], axial[j + 1]), xytext=(t[j + 1] + 0.6, axial[j + 1] - 14),
                     fontsize=6.5, arrowprops=dict(arrowstyle="->", linewidth=0.6))
    ax2.set_xlabel("时间 / s")
    ax2.set_ylabel("角度 / (°)")
    ax2.set_title(f"(b) 运动范围 {result.motion_range_deg:.0f}°，"
                  f"轴拟合 RMS {result.rms_error_deg:.1f}°")
    ax2.legend(fontsize=6.5, frameon=False, loc="upper right")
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
