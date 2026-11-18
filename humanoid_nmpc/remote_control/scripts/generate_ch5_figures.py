#!/usr/bin/env python3
"""Generate the Chapter 5 data figures (vector PDF, English labels).

* ``ch5_collision_geometry.pdf``: the torso AABB and the three arm capsules of
  the real collision module (``remote_control.g1_arm_collision``) for one
  logged target from the S06 collision record, before and after the
  shoulder-roll projection.  Geometry is not redrawn by hand, so the figure
  matches the implementation exactly.
* ``ch5_authority_weight.pdf``: the half-cosine take-over and release weights
  of the Arm SDK bridge compared with a linear ramp.

Run::

    ~/miniconda3/envs/unitree-rl/bin/python \
        humanoid_nmpc/remote_control/scripts/generate_ch5_figures.py
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402

SCRIPT_DIR = Path(__file__).resolve().parent
PKG_ROOT = SCRIPT_DIR.parent
sys.path.insert(0, str(PKG_ROOT))
sys.path.insert(0, str(SCRIPT_DIR))
from remote_control import g1_arm_collision as g1c  # noqa: E402
import generate_ch6_figures as ch6  # noqa: E402  (shared style and palette)

WORKSPACE = PKG_ROOT.parents[3]
FIG_DIR = PKG_ROOT / "docs" / "figures"
C = ch6.C
RAW, SAFE = C["verm"], C["blue"]


def stadium(a2: np.ndarray, b2: np.ndarray, r: float, n: int = 24) -> np.ndarray:
    """Outline of the 2-D projection of a capsule (segment a-b, radius r)."""
    d = b2 - a2
    length = float(np.linalg.norm(d))
    ang = np.arctan2(d[1], d[0]) if length > 1e-9 else 0.0
    t1 = np.linspace(ang + np.pi / 2, ang + 3 * np.pi / 2, n)
    t2 = np.linspace(ang - np.pi / 2, ang + np.pi / 2, n)
    cap_a = a2 + r * np.c_[np.cos(t1), np.sin(t1)]
    cap_b = b2 + r * np.c_[np.cos(t2), np.sin(t2)]
    return np.vstack([cap_a, cap_b])


def capsules(q: np.ndarray):
    p = g1c.g1_left_arm_points(q)
    upper_start = p.shoulder_yaw + 0.35 * (p.elbow - p.shoulder_yaw)
    return p, [
        ("upper arm", upper_start, p.elbow, g1c.UPPER_ARM_RADIUS_M),
        ("forearm", p.elbow, p.wrist, g1c.FOREARM_RADIUS_M),
        ("hand", p.wrist, p.hand_tip, g1c.HAND_RADIUS_M),
    ]


def fig_collision_geometry(formal_dir: Path, out_dir: Path) -> dict:
    path = sorted((formal_dir / "S06" / "collision_guard_on").glob("dual_retargeting_*.npz"))[0]
    with np.load(path, allow_pickle=False) as data:
        raw_clear = data["collision_raw_clearance_m"]
        i = int(np.argmin(raw_clear))
        q_raw = np.asarray(data["pre_collision_joint_angles_rad"][i], dtype=float)
        t_s = float((data["stamp_ns"][i] - data["stamp_ns"][0]) * 1e-9)
    result = g1c.G1ArmCollisionFilter().filter(q_raw)
    q_safe = result.angles_rad

    # (axis index, label) for front view (y right, z up) and top view (y right, x up).
    views = [((1, 2), "(a) Front view", "$y_G$ (m)", "$z_G$ (m)"),
             ((1, 0), "(b) Top view", "$y_G$ (m)", "$x_G$ (m)")]
    fig, axes = plt.subplots(1, 2, figsize=(ch6.TEXT_WIDTH_IN, 3.3))
    lo, hi = g1c.TORSO_MIN, g1c.TORSO_MAX
    margin = 0.025
    for ax, ((h, v), title, xl, yl) in zip(axes, views):
        ax.add_patch(Rectangle((lo[h], lo[v]), hi[h] - lo[h], hi[v] - lo[v],
                               fc=C["light"], ec=C["black"], lw=0.8, zorder=1))
        ax.add_patch(Rectangle((lo[h] - margin, lo[v] - margin), hi[h] - lo[h] + 2 * margin,
                               hi[v] - lo[v] + 2 * margin, fc="none", ec=C["grey"], lw=0.7,
                               ls=(0, (3, 2)), zorder=1))
        for q, col, alpha in ((q_raw, RAW, 0.28), (q_safe, SAFE, 0.28)):
            p, caps = capsules(q)
            chain = np.array([g1c.SHOULDER_PITCH_ORIGIN, p.shoulder_yaw, p.elbow, p.wrist, p.hand_tip])
            for _, a, b, r in caps:
                ax.add_patch(Polygon(stadium(a[[h, v]], b[[h, v]], r), closed=True, fc=col,
                                     ec=col, alpha=alpha, lw=0.6, zorder=3))
            ax.plot(chain[:, h], chain[:, v], "-", color=col, lw=1.0, zorder=4)
            ax.plot(chain[1:4, h], chain[1:4, v], "o", color=col, ms=2.5, zorder=5)
        sh = g1c.SHOULDER_PITCH_ORIGIN
        ax.plot(sh[h], sh[v], "s", color=C["black"], ms=3.5, zorder=6)
        ax.set_aspect("equal")
        ax.set_title(title, fontweight="normal")
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.grid(alpha=0.5)
    axes[0].text(0.0, 0.14, "torso\nAABB", ha="center", va="center", fontsize=7)
    axes[0].set_xlim(-0.14, 0.32)
    axes[0].set_ylim(-0.18, 0.34)
    axes[1].set_xlim(-0.14, 0.32)
    axes[1].set_ylim(-0.10, 0.44)
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles = [
        Patch(fc=RAW, alpha=0.4, ec=RAW,
              label=f"Unprotected target, clearance {1000 * result.raw_clearance_m:.1f} mm"),
        Patch(fc=SAFE, alpha=0.4, ec=SAFE,
              label=f"Protected target (+{np.degrees(result.shoulder_roll_adjustment_rad):.1f}° roll), "
                    f"{1000 * result.safe_clearance_m:.1f} mm"),
        Line2D([], [], color=C["grey"], ls=(0, (3, 2)), lw=0.8, label="Torso AABB + 25 mm margin"),
        Line2D([], [], marker="s", ls="", color=C["black"], ms=3.5, label="Shoulder pitch joint"),
    ]
    fig.legend(handles=handles, loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.09), fontsize=7)
    fig.tight_layout(w_pad=2.0)
    ch6.save(fig, "ch5_collision_geometry", out_dir)
    return {"time_s": round(t_s, 2), "q_raw_deg": np.degrees(q_raw).round(1).tolist(),
            "raw_mm": 1000 * result.raw_clearance_m, "safe_mm": 1000 * result.safe_clearance_m,
            "roll_adjust_deg": float(np.degrees(result.shoulder_roll_adjustment_rad)),
            "limiting_link": result.limiting_link}


def fig_authority_weight(out_dir: Path) -> None:
    rho = np.linspace(0, 1, 400)
    cos_w = 0.5 - 0.5 * np.cos(np.pi * rho)
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(ch6.TEXT_WIDTH_IN, 2.1))
    a0.plot(20 * rho, cos_w, color=C["blue"], lw=1.3, label="Half-cosine (used)")
    a0.plot(20 * rho, rho, color=C["grey"], lw=1.0, ls="--", label="Linear")
    a0.set_xlabel("Time since confirmation (s)")
    a0.set_ylabel("Arm SDK weight $w$")
    a0.set_title("(a) Take-over, 20 s", fontweight="normal")
    a0.legend(loc="upper left")
    a1.plot(20 * rho, 1 - cos_w, color=C["blue"], lw=1.3)
    a1.plot(20 * rho, 1 - rho, color=C["grey"], lw=1.0, ls="--")
    a1.set_xlabel("Time since release start (s)")
    a1.set_title("(b) Release from $w_0=1$, 20 s", fontweight="normal")
    for ax in (a0, a1):
        ax.set_xlim(0, 20)
        ax.set_ylim(-0.03, 1.05)
        ax.set_xticks([0, 5, 10, 15, 20])
    fig.tight_layout(w_pad=1.5)
    ch6.save(fig, "ch5_authority_weight", out_dir)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--formal-em-dir", type=Path,
                        default=WORKSPACE / "calibration_logs" / "formal_em")
    parser.add_argument("--output-dir", type=Path, default=FIG_DIR)
    args = parser.parse_args()
    ch6.setup_style()
    print(fig_collision_geometry(args.formal_em_dir, args.output_dir))
    fig_authority_weight(args.output_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
