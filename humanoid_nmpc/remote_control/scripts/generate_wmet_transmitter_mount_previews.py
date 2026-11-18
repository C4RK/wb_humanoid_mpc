#!/usr/bin/env python3
"""Render dependency-light PNG previews of the transmitter strap mount."""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[1]
ASSET_DIR = ROOT / "assets" / "wmet_transmitter_strap_mount"
FONT_REGULAR = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
FONT_BOLD = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")


def font(size: int, bold: bool = False):
    path = FONT_BOLD if bold else FONT_REGULAR
    if not path.exists():
        path = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
    return ImageFont.truetype(str(path), size)


def load_binary_stl(path: Path) -> np.ndarray:
    with path.open("rb") as stream:
        stream.read(80)
        triangle_count = struct.unpack("<I", stream.read(4))[0]
        dtype = np.dtype(
            [
                ("normal", "<f4", (3,)),
                ("vertices", "<f4", (3, 3)),
                ("attribute", "<u2"),
            ]
        )
        records = np.fromfile(stream, dtype=dtype, count=triangle_count)
    if len(records) != triangle_count:
        raise RuntimeError(f"incomplete binary STL: {path}")
    return records["vertices"].astype(float)


def cuboid_triangles(center, size) -> np.ndarray:
    cx, cy, cz = center
    sx, sy, sz = (value / 2.0 for value in size)
    vertices = np.asarray(
        [
            [cx - sx, cy - sy, cz - sz],
            [cx + sx, cy - sy, cz - sz],
            [cx + sx, cy + sy, cz - sz],
            [cx - sx, cy + sy, cz - sz],
            [cx - sx, cy - sy, cz + sz],
            [cx + sx, cy - sy, cz + sz],
            [cx + sx, cy + sy, cz + sz],
            [cx - sx, cy + sy, cz + sz],
        ],
        dtype=float,
    )
    faces = np.asarray([
        (0, 2, 1), (0, 3, 2),
        (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4),
        (1, 2, 6), (1, 6, 5),
        (2, 3, 7), (2, 7, 6),
        (3, 0, 4), (3, 4, 7),
    ])
    return vertices[faces]


def stepped_transmitter(p: dict, d: dict) -> list[np.ndarray]:
    low_length = p["transmitter_length"] - p["tall_length"]
    low_center_y = -p["transmitter_length"] / 2.0 + low_length / 2.0
    tall_center_y = p["transmitter_length"] / 2.0 - p["tall_length"] / 2.0
    return [
        cuboid_triangles(
            (0.0, low_center_y, d["device_bottom_z"] + p["low_height"] / 2.0),
            (p["transmitter_width"], low_length, p["low_height"]),
        ),
        cuboid_triangles(
            (0.0, tall_center_y, d["device_bottom_z"] + p["tall_height"] / 2.0),
            (p["transmitter_width"], p["tall_length"], p["tall_height"]),
        ),
    ]


def rotation(elev_deg: float, azim_deg: float) -> np.ndarray:
    elev = math.radians(elev_deg)
    azim = math.radians(azim_deg)
    rz = np.asarray([
        [math.cos(azim), -math.sin(azim), 0.0],
        [math.sin(azim), math.cos(azim), 0.0],
        [0.0, 0.0, 1.0],
    ])
    rx = np.asarray([
        [1.0, 0.0, 0.0],
        [0.0, math.cos(elev), -math.sin(elev)],
        [0.0, math.sin(elev), math.cos(elev)],
    ])
    return rx @ rz


def rgb(value: str) -> tuple[int, int, int]:
    value = value.lstrip("#")
    return tuple(int(value[index:index + 2], 16) for index in (0, 2, 4))


def project_scene(meshes, lines, elev: float, azim: float, canvas=(1600, 1200)):
    matrix = rotation(elev, azim)
    transformed = []
    all_xy = []
    for triangles, color, alpha in meshes:
        moved = triangles @ matrix.T
        transformed.append((moved, color, alpha))
        all_xy.append(moved[:, :, :2].reshape(-1, 2))
    transformed_lines = []
    for start, end, color, width in lines:
        moved = np.asarray([start, end], dtype=float) @ matrix.T
        transformed_lines.append((moved, color, width))
        all_xy.append(moved[:, :2])

    xy = np.concatenate(all_xy, axis=0)
    minimum = xy.min(axis=0)
    maximum = xy.max(axis=0)
    plot_box = (105, 155, canvas[0] - 105, canvas[1] - 115)
    available = np.asarray([plot_box[2] - plot_box[0], plot_box[3] - plot_box[1]])
    span = np.maximum(maximum - minimum, 1.0)
    scale = float(np.min(available / span) * 0.88)
    center_world = (minimum + maximum) / 2.0
    center_screen = np.asarray([(plot_box[0] + plot_box[2]) / 2.0,
                                (plot_box[1] + plot_box[3]) / 2.0])

    def screen(points):
        out = (points[:, :2] - center_world) * scale + center_screen
        out[:, 1] = 2.0 * center_screen[1] - out[:, 1]
        return out

    return transformed, transformed_lines, screen


def save_3d_view(
    output: Path,
    carrier: np.ndarray,
    *,
    title: str,
    subtitle: str,
    elev: float,
    azim: float,
    transmitter: list[np.ndarray] | None = None,
    pin_line=None,
    carrier_alpha: int = 255,
):
    meshes = [(carrier, "#4c8fc7", carrier_alpha)]
    if transmitter:
        meshes.extend((segment, "#efe2bc", 255) for segment in transmitter)
    lines = []
    if pin_line:
        lines.append((pin_line[0], pin_line[1], "#d62828", 7))
    transformed, transformed_lines, screen = project_scene(
        meshes, lines, elev, azim
    )

    image = Image.new("RGB", (1600, 1200), "white")
    draw = ImageDraw.Draw(image, "RGBA")
    draw.text((800, 52), title, font=font(38, True), fill="#202124", anchor="mm")
    draw.text((800, 100), subtitle, font=font(23), fill="#5f6368", anchor="mm")

    faces = []
    light = np.asarray([0.3, -0.4, 0.86])
    light /= np.linalg.norm(light)
    for moved, color, alpha in transformed:
        base = np.asarray(rgb(color))
        for triangle in moved:
            normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
            norm = np.linalg.norm(normal)
            if norm == 0.0:
                continue
            normal /= norm
            shade = 0.62 + 0.38 * abs(float(np.dot(normal, light)))
            shaded = tuple(int(min(255, value * shade)) for value in base)
            faces.append((float(triangle[:, 2].mean()), triangle, shaded, alpha))
    faces.sort(key=lambda item: item[0])
    for _, triangle, color, alpha in faces:
        points = [tuple(value) for value in screen(triangle)]
        draw.polygon(points, fill=(*color, alpha), outline=(32, 48, 60, min(alpha + 30, 255)))

    for moved, color, width in transformed_lines:
        points = [tuple(value) for value in screen(moved)]
        draw.line(points, fill=color, width=width)

    if pin_line:
        draw.line((1150, 1100, 1220, 1100), fill="#d62828", width=7)
        draw.text((1235, 1100), "1.75 mm non-metal filament gate",
                  font=font(22), fill="#202124", anchor="lm")
    image.save(output, dpi=(170, 170), optimize=True)


def save_strap_diagram(output: Path, p: dict, d: dict):
    image = Image.new("RGB", (1800, 1450), "white")
    draw = ImageDraw.Draw(image)
    draw.text((900, 55), "Two 25 mm chest straps — body-facing view",
              font=font(38, True), fill="#202124", anchor="mm")
    draw.text((900, 104), "Foam is attached to this face; keep all four slots open",
              font=font(23), fill="#5f6368", anchor="mm")

    scale = 11.0
    center = np.asarray([640.0, 760.0])

    def xy(x, y):
        return (center[0] + x * scale, center[1] - y * scale)

    x0, y0 = xy(-p["base_width"] / 2, p["base_length"] / 2)
    x1, y1 = xy(p["base_width"] / 2, -p["base_length"] / 2)
    draw.rounded_rectangle((x0, y0, x1, y1), radius=35,
                           fill="#4c8fc7", outline="#17324d", width=5)

    low_length = p["transmitter_length"] - p["tall_length"]
    tx0, ty0 = xy(-p["transmitter_width"] / 2, p["transmitter_length"] / 2)
    tx1, transition = xy(p["transmitter_width"] / 2, d["transition_y"])
    _, ty1 = xy(0, -p["transmitter_length"] / 2)
    draw.rectangle((tx0, transition, tx1, ty1), fill="#efe2bc",
                   outline="#725f3c", width=4)
    draw.rectangle((tx0, ty0, tx1, transition), fill="#d2b77a",
                   outline="#725f3c", width=4)
    draw.text(((tx0 + tx1) / 2, (transition + ty1) / 2), "22 mm LOW",
              font=font(24, True), fill="#5d4b2d", anchor="mm")
    draw.text(((tx0 + tx1) / 2, (ty0 + transition) / 2), "32 mm TALL",
              font=font(24, True), fill="#5d4b2d", anchor="mm")

    for x in (-p["strap_slot_x"], p["strap_slot_x"]):
        for y in (-p["strap_slot_y"], p["strap_slot_y"]):
            sx0, sy0 = xy(x - p["strap_slot_width"] / 2,
                          y + p["strap_slot_length"] / 2)
            sx1, sy1 = xy(x + p["strap_slot_width"] / 2,
                          y - p["strap_slot_length"] / 2)
            draw.rectangle((sx0, sy0, sx1, sy1), fill="#20252b")

    for y, text in ((p["strap_slot_y"], "UPPER CHEST STRAP"),
                    (-p["strap_slot_y"], "LOWER CHEST STRAP")):
        start = xy(p["strap_slot_x"], y)
        end = (1170, start[1])
        draw.line((start, end), fill="#37474f", width=4)
        draw.polygon([(start[0], start[1]), (start[0] + 20, start[1] - 10),
                      (start[0] + 20, start[1] + 10)], fill="#37474f")
        draw.text((1190, start[1]), text + " wraps around torso",
                  font=font(23), fill="#202124", anchor="lm")

    switch_start = xy(p["transmitter_width"] / 2, 0)
    draw.line((switch_start, (1170, switch_start[1])), fill="#c62828", width=4)
    draw.text((1190, switch_start[1]), "+X OPEN SWITCH SIDE",
              font=font(23, True), fill="#c62828", anchor="lm")
    draw.text((640, 170), "+Y / 31 mm TALL END", font=font(25, True),
              fill="#202124", anchor="mm")
    draw.text((640, 1345), "-Y / 45 mm LOW END", font=font(25, True),
              fill="#202124", anchor="mm")
    image.save(output, dpi=(170, 170), optimize=True)


def main() -> int:
    manifest = json.loads((ASSET_DIR / "parameters.json").read_text())
    p = manifest["parameters"]
    d = manifest["derived"]
    carrier = load_binary_stl(ASSET_DIR / "wmet_transmitter_strap_mount.stl")
    coupon = load_binary_stl(ASSET_DIR / "wmet_transmitter_fit_coupon.stl")
    transmitter = stepped_transmitter(p, d)
    pin = (
        (d["pin_x"], d["low_outer_y"] - 2.0, d["pin_z"]),
        (d["pin_x"], d["tall_outer_y"] + 2.0, d["pin_z"]),
    )

    save_3d_view(
        ASSET_DIR / "preview_01_isometric.png",
        carrier,
        title="Stepped WEMT transmitter chest-strap mount",
        subtitle="76 × 90 mm base; low and tall retaining lips",
        elev=27,
        azim=-48,
    )
    save_3d_view(
        ASSET_DIR / "preview_02_transmitter_installed.png",
        carrier,
        title="Transmitter installed",
        subtitle="Sideways loading with removable non-metal filament gate",
        elev=25,
        azim=-44,
        transmitter=transmitter,
        pin_line=pin,
        carrier_alpha=105,
    )
    save_3d_view(
        ASSET_DIR / "preview_03_switch_side.png",
        carrier,
        title="Open switch-side insertion face",
        subtitle="The gate is 14 mm above the transmitter bottom",
        elev=8,
        azim=0,
        transmitter=transmitter,
        pin_line=pin,
        carrier_alpha=95,
    )
    save_strap_diagram(ASSET_DIR / "preview_04_strap_routing.png", p, d)
    save_3d_view(
        ASSET_DIR / "preview_05_fit_coupon.png",
        coupon,
        title="Low/tall end fit coupon",
        subtitle="Print and test this before the complete chest mount",
        elev=25,
        azim=-48,
    )
    print(f"Wrote previews to {ASSET_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
