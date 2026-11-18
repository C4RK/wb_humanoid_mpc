#!/usr/bin/env python3
"""Render the receiver / transmitter mount views for thesis Fig. 3.2(b) as vector PDFs.

Reuses the STL loaders and geometry helpers of the asset preview scripts, but draws
both views with matplotlib (vector output, no English titles) into docs/figures/:

  ch3_receiver_mount.pdf     receiver strap mount (body side, receiver not drawn)
  ch3_transmitter_mount.pdf  transmitter chest mount with transmitter and filament gate
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

import generate_wmet_strap_mount_previews as rx_prev  # noqa: E402
import generate_wmet_transmitter_mount_previews as tx_prev  # noqa: E402

OUT_DIR = SCRIPT_DIR.parent / "docs" / "figures"

plt.rcParams.update({"pdf.fonttype": 42, "font.size": 9})


def render(output: Path, meshes, *, elev: float, azim: float, pin=None) -> None:
    fig = plt.figure(figsize=(4.2, 3.6), facecolor="white")
    ax = fig.add_subplot(111, projection="3d")
    # One collection for all meshes so matplotlib depth-sorts per face, not per mesh.
    from matplotlib.colors import to_rgba
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    arrays, faces, edges = [], [], []
    for triangles, color, edge, alpha, _width in meshes:
        arrays.append(triangles)
        faces += [to_rgba(color, alpha)] * len(triangles)
        edges += [to_rgba(edge, min(1.0, alpha + 0.2))] * len(triangles)
    collection = Poly3DCollection(np.concatenate(arrays), facecolors=faces,
                                  edgecolors=edges, linewidths=0.1)
    ax.add_collection3d(collection)
    if pin is not None:
        start, end = np.asarray(pin[0]), np.asarray(pin[1])
        ax.plot(*zip(start, end), color="#d62828", linewidth=2.2, zorder=10)
    rx_prev.set_equal_limits(ax, arrays)
    ax.set_xlabel("X / mm", labelpad=-2)
    ax.set_ylabel("Y / mm", labelpad=-2)
    ax.set_zlabel("Z / mm", labelpad=-4)
    ax.tick_params(labelsize=7, pad=0)
    ax.set_proj_type("ortho")
    ax.grid(True, alpha=0.25)
    ax.view_init(elev=elev, azim=azim)
    fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
    fig.savefig(output, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def receiver_figure() -> None:
    asset = rx_prev.ASSET_DIR
    manifest = json.loads((asset / "parameters.json").read_text())
    p, d = manifest["parameters"], manifest["derived"]
    carrier = rx_prev.load_binary_stl(asset / "wmet_receiver_strap_mount.stl")
    receiver = rx_prev.cuboid_triangles(
        (0.0, (d["receiver_distal_y"] + d["receiver_proximal_y"]) / 2.0,
         d["receiver_face_z"] + p["receiver_thickness"] / 2.0),
        (p["receiver_width"], p["receiver_length"], p["receiver_thickness"]),
    )
    # The receiver block is not drawn: matplotlib's painter sorting lets it poke
    # through the rails. `receiver` is kept for reference / future renderers.
    del receiver
    render(
        OUT_DIR / "ch3_receiver_mount.pdf",
        [(carrier, "#4c8fc7", "#1f2933", 1.0, 0.08)],
        elev=28, azim=-55,
    )


def transmitter_figure() -> None:
    asset = tx_prev.ASSET_DIR
    manifest = json.loads((asset / "parameters.json").read_text())
    p, d = manifest["parameters"], manifest["derived"]
    carrier = tx_prev.load_binary_stl(asset / "wmet_transmitter_strap_mount.stl")
    transmitter = np.concatenate(tx_prev.stepped_transmitter(p, d))
    pin = ((d["pin_x"], d["low_outer_y"] - 2.0, d["pin_z"]),
           (d["pin_x"], d["tall_outer_y"] + 2.0, d["pin_z"]))
    render(
        OUT_DIR / "ch3_transmitter_mount.pdf",
        [(carrier, "#4c8fc7", "#1f2933", 0.45, 0.08),
         (transmitter, "#efe2bc", "#6b5d3a", 1.0, 0.15)],
        elev=27, azim=-48, pin=pin,
    )


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    receiver_figure()
    transmitter_figure()
    for name in ("ch3_receiver_mount.pdf", "ch3_transmitter_mount.pdf"):
        print(OUT_DIR / name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
