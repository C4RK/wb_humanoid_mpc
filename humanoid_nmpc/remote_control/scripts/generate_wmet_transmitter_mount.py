#!/usr/bin/env python3
"""Generate a stepped WEMT transmitter chest-strap mount.

The 76 x 39 mm transmitter has a flat bottom and a stepped top: a 45 mm
low section is 22 mm high and a 31 mm tall section is 32 mm high.  The mount
therefore loads the transmitter sideways, through the switch-side opening.
The low and tall ends have separate upper retaining lips at the correct
heights.  A removable 1.75 mm filament gate prevents the transmitter from
sliding back out while leaving the low-mounted switch visible.

Coordinate convention:

* +Y is the 31 mm tall end; -Y is the 45 mm low end.
* +X is the switch-side insertion opening; -X is the closed side.
* Z=0 is the body-facing base surface placed on the print bed.
* +Z points away from the body, through the transmitter.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - depends on local CAD tooling
    cq = None


@dataclass(frozen=True)
class TransmitterMountParameters:
    # Measured transmitter enclosure, millimetres.
    transmitter_length: float = 76.0
    transmitter_width: float = 39.0
    low_height: float = 22.0
    tall_height: float = 32.0
    tall_length: float = 31.0

    # Printed chest plate.
    base_width: float = 76.0
    base_length: float = 90.0
    base_thickness: float = 3.0
    base_corner_radius: float = 4.0

    # FDM sliding clearance.  Values apply independently to each side/end.
    side_clearance: float = 0.45
    end_clearance: float = 0.40
    height_clearance: float = 0.60
    wall_thickness: float = 2.4
    lip_overhang: float = 1.5
    lip_thickness: float = 2.0

    # Two independent 25 mm hook-and-loop chest straps.
    strap_width: float = 25.0
    strap_slot_length: float = 27.0
    strap_slot_width: float = 4.0
    strap_slot_x: float = 32.0
    strap_slot_y: float = 22.5

    # A long, non-metallic 1.75 mm filament gate crosses the open side above
    # the low-mounted switch.  The hole is deliberately larger than filament.
    retaining_pin_diameter: float = 2.1
    retaining_pin_height_from_device_bottom: float = 14.0

    # Body comfort and first-print fit coupon.
    recommended_foam_thickness: float = 3.0
    coupon_width: float = 24.0
    coupon_extra_length: float = 5.0


def _rounded_base(width: float, length: float, thickness: float, radius: float):
    base = cq.Workplane("XY").box(
        width, length, thickness, centered=(True, True, False)
    )
    return base.edges("|Z").fillet(radius)


def _dimensions(p: TransmitterMountParameters) -> dict[str, float]:
    inner_width = p.transmitter_width + 2.0 * p.side_clearance
    inner_length = p.transmitter_length + 2.0 * p.end_clearance
    outer_channel_width = inner_width + 2.0 * p.wall_thickness
    outer_channel_length = inner_length + 2.0 * p.wall_thickness

    device_bottom_z = p.base_thickness
    low_top_z = device_bottom_z + p.low_height
    tall_top_z = device_bottom_z + p.tall_height
    low_lip_under_z = low_top_z + p.height_clearance
    tall_lip_under_z = tall_top_z + p.height_clearance
    low_channel_top_z = low_lip_under_z + p.lip_thickness
    tall_channel_top_z = tall_lip_under_z + p.lip_thickness

    low_length = p.transmitter_length - p.tall_length
    transition_y = p.transmitter_length / 2.0 - p.tall_length
    closed_inner_x = -inner_width / 2.0
    closed_outer_x = closed_inner_x - p.wall_thickness
    open_inner_x = inner_width / 2.0
    open_outer_x = open_inner_x + p.wall_thickness
    low_inner_y = -inner_length / 2.0
    low_outer_y = low_inner_y - p.wall_thickness
    tall_inner_y = inner_length / 2.0
    tall_outer_y = tall_inner_y + p.wall_thickness

    pin_x = open_inner_x + p.retaining_pin_diameter / 2.0
    pin_z = (
        device_bottom_z + p.retaining_pin_height_from_device_bottom
    )

    return {
        "inner_width": inner_width,
        "inner_length": inner_length,
        "outer_channel_width": outer_channel_width,
        "outer_channel_length": outer_channel_length,
        "device_bottom_z": device_bottom_z,
        "low_top_z": low_top_z,
        "tall_top_z": tall_top_z,
        "low_lip_under_z": low_lip_under_z,
        "tall_lip_under_z": tall_lip_under_z,
        "low_channel_top_z": low_channel_top_z,
        "tall_channel_top_z": tall_channel_top_z,
        "low_length": low_length,
        "transition_y": transition_y,
        "closed_inner_x": closed_inner_x,
        "closed_outer_x": closed_outer_x,
        "open_inner_x": open_inner_x,
        "open_outer_x": open_outer_x,
        "low_inner_y": low_inner_y,
        "low_outer_y": low_outer_y,
        "tall_inner_y": tall_inner_y,
        "tall_outer_y": tall_outer_y,
        "pin_x": pin_x,
        "pin_z": pin_z,
    }


def _cut_strap_slots(model, p: TransmitterMountParameters):
    for x in (-p.strap_slot_x, p.strap_slot_x):
        for y in (-p.strap_slot_y, p.strap_slot_y):
            slot = (
                cq.Workplane("XY")
                .workplane(offset=-0.5)
                .center(x, y)
                .rect(p.strap_slot_width, p.strap_slot_length)
                .extrude(p.base_thickness + 1.0)
            )
            model = model.cut(slot)
    return model


def _add_end_rail(
    model,
    p: TransmitterMountParameters,
    d: dict[str, float],
    *,
    tall: bool,
    rail_x_length: float | None = None,
):
    if rail_x_length is None:
        rail_x_length = d["outer_channel_width"]
    sign = 1.0 if tall else -1.0
    inner_y = d["tall_inner_y"] if tall else d["low_inner_y"]
    outer_y = d["tall_outer_y"] if tall else d["low_outer_y"]
    top_z = d["tall_channel_top_z"] if tall else d["low_channel_top_z"]
    lip_under_z = d["tall_lip_under_z"] if tall else d["low_lip_under_z"]

    wall = (
        cq.Workplane("XY")
        .box(
            rail_x_length,
            p.wall_thickness,
            top_z - p.base_thickness,
            centered=(True, True, False),
        )
        .translate((0.0, (inner_y + outer_y) / 2.0, p.base_thickness))
    )
    model = model.union(wall)

    lip_y = inner_y - sign * p.lip_overhang / 2.0
    lip = (
        cq.Workplane("XY")
        .box(
            rail_x_length,
            p.lip_overhang,
            p.lip_thickness,
            centered=(True, True, False),
        )
        .translate((0.0, lip_y, lip_under_z))
    )
    return model.union(lip)


def _add_closed_stepped_side(
    model,
    p: TransmitterMountParameters,
    d: dict[str, float],
):
    wall_center_x = (d["closed_inner_x"] + d["closed_outer_x"]) / 2.0
    lip_center_x = d["closed_inner_x"] + p.lip_overhang / 2.0

    # The step is at +7 mm for a 45 mm low and 31 mm tall section.
    low_y0 = -p.transmitter_length / 2.0 - p.end_clearance
    low_y1 = d["transition_y"]
    tall_y0 = d["transition_y"]
    tall_y1 = p.transmitter_length / 2.0 + p.end_clearance

    for y0, y1, top_z, lip_under_z in (
        (low_y0, low_y1, d["low_channel_top_z"], d["low_lip_under_z"]),
        (tall_y0, tall_y1, d["tall_channel_top_z"], d["tall_lip_under_z"]),
    ):
        length = y1 - y0
        center_y = (y0 + y1) / 2.0
        wall = (
            cq.Workplane("XY")
            .box(
                p.wall_thickness,
                length,
                top_z - p.base_thickness,
                centered=(True, True, False),
            )
            .translate((wall_center_x, center_y, p.base_thickness))
        )
        model = model.union(wall)
        lip = (
            cq.Workplane("XY")
            .box(
                p.lip_overhang,
                length,
                p.lip_thickness,
                centered=(True, True, False),
            )
            .translate((lip_center_x, center_y, lip_under_z))
        )
        model = model.union(lip)
    return model


def _cut_retaining_pin_hole(
    model,
    p: TransmitterMountParameters,
    d: dict[str, float],
):
    # XZ workplane extrudes along Y.  The hole crosses both end rails and the
    # open switch-side face; the filament itself acts as a removable gate.
    hole = (
        cq.Workplane("XZ")
        .center(d["pin_x"], d["pin_z"])
        .circle(p.retaining_pin_diameter / 2.0)
        .extrude(d["outer_channel_length"] + 4.0, both=True)
    )
    return model.cut(hole)


def _add_tall_end_arrow(model, p: TransmitterMountParameters):
    # Small raised arrow on the exposed tall-end edge of the base.
    points = [
        (-3.0, -2.0),
        (0.0, 2.5),
        (3.0, -2.0),
        (1.0, -2.0),
        (1.0, -4.5),
        (-1.0, -4.5),
        (-1.0, -2.0),
    ]
    arrow = (
        cq.Workplane("XY")
        .workplane(offset=p.base_thickness)
        .center(0.0, p.base_length / 2.0 - 3.0)
        .polyline(points)
        .close()
        .extrude(0.7)
    )
    return model.union(arrow)


def make_fit_coupon(p: TransmitterMountParameters):
    d = _dimensions(p)
    coupon_length = d["outer_channel_length"] + p.coupon_extra_length
    base = _rounded_base(
        p.coupon_width,
        coupon_length,
        p.base_thickness,
        radius=2.0,
    )
    model = _add_end_rail(
        base, p, d, tall=False, rail_x_length=p.coupon_width
    )
    model = _add_end_rail(
        model, p, d, tall=True, rail_x_length=p.coupon_width
    )
    return model


def make_strap_mount(p: TransmitterMountParameters):
    d = _dimensions(p)
    base = _rounded_base(
        p.base_width,
        p.base_length,
        p.base_thickness,
        p.base_corner_radius,
    )
    model = _cut_strap_slots(base, p)
    model = _add_end_rail(model, p, d, tall=False)
    model = _add_end_rail(model, p, d, tall=True)
    model = _add_closed_stepped_side(model, p, d)
    model = _cut_retaining_pin_hole(model, p, d)
    return _add_tall_end_arrow(model, p)


def _export(shape, output_dir: Path, stem: str) -> None:
    cq.exporters.export(shape, str(output_dir / f"{stem}.step"))
    cq.exporters.export(
        shape,
        str(output_dir / f"{stem}.stl"),
        tolerance=0.05,
        angularTolerance=0.1,
    )


def _write_manifest(output_dir: Path, p: TransmitterMountParameters) -> None:
    d = _dimensions(p)
    manifest = {
        "units": "mm",
        "model": "stepped WEMT transmitter chest-strap mount",
        "measurement_assumption": {
            "overall": "76 x 39 mm flat-bottom enclosure",
            "low_section": "45 mm long x 22 mm high",
            "tall_section": "31 mm long x 32 mm high",
            "switch": "on the +X insertion side; approximately 1 mm proud",
        },
        "coordinate_convention": {
            "+Y": "31 mm tall end",
            "-Y": "45 mm low end",
            "+X": "switch-side insertion/removal opening",
            "-X": "closed stepped side",
            "Z=0": "body-facing base surface placed on print bed",
            "+Z": "outward from torso through transmitter",
        },
        "parameters": asdict(p),
        "derived": d,
        "overall": {
            "printed_width": p.base_width,
            "printed_length": p.base_length,
            "printed_height": d["tall_channel_top_z"],
            "height_with_uncompressed_foam": (
                d["tall_channel_top_z"] + p.recommended_foam_thickness
            ),
            "recommended_filament_gate_length": (
                d["outer_channel_length"] + 5.0
            ),
        },
        "printing": {
            "recommended_material": "PETG",
            "prototype_material": "PLA",
            "forbidden_near_em_device": (
                "magnets, ferromagnetic screws/buckles, carbon-fibre-filled filament"
            ),
            "layer_height": 0.2,
            "perimeters": 4,
            "infill_percent": "30-40",
            "orientation": "print flat body-facing base surface on build plate",
            "supports": "none expected; inspect retaining-hole bridging",
        },
    }
    (output_dir / "parameters.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def _validate(shape, name: str) -> None:
    solid = shape.val()
    if not solid.isValid():
        raise RuntimeError(f"{name} is not a valid solid")
    if len(shape.solids().vals()) != 1:
        raise RuntimeError(f"{name} must contain exactly one solid")


def main() -> int:
    if cq is None:
        raise SystemExit(
            "CadQuery is required for the smooth solid export. Install it with "
            "`python3 -m pip install cadquery`, or run "
            "`generate_wmet_transmitter_mount_fallback.py` for a watertight "
            "orthogonal STL, SCAD source and faceted STEP."
        )
    parser = argparse.ArgumentParser(description=__doc__)
    default_output = (
        Path(__file__).resolve().parents[1]
        / "assets"
        / "wmet_transmitter_strap_mount"
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=default_output,
        help=f"output directory (default: {default_output})",
    )
    parser.add_argument(
        "--side-clearance",
        type=float,
        default=TransmitterMountParameters.side_clearance,
        help="clearance on each switch-side sliding face in mm",
    )
    parser.add_argument(
        "--end-clearance",
        type=float,
        default=TransmitterMountParameters.end_clearance,
        help="clearance at each 76 mm enclosure end in mm",
    )
    parser.add_argument(
        "--height-clearance",
        type=float,
        default=TransmitterMountParameters.height_clearance,
        help="clearance below low/tall retaining lips in mm",
    )
    args = parser.parse_args()

    p = TransmitterMountParameters(
        side_clearance=args.side_clearance,
        end_clearance=args.end_clearance,
        height_clearance=args.height_clearance,
    )
    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    coupon = make_fit_coupon(p)
    mount = make_strap_mount(p)
    _validate(coupon, "fit coupon")
    _validate(mount, "transmitter strap mount")
    _export(coupon, output_dir, "wmet_transmitter_fit_coupon")
    _export(mount, output_dir, "wmet_transmitter_strap_mount")
    _write_manifest(output_dir, p)

    bbox = mount.val().BoundingBox()
    print(f"Generated CAD files in {output_dir}")
    print("  wmet_transmitter_fit_coupon.step/.stl")
    print("  wmet_transmitter_strap_mount.step/.stl")
    print("  parameters.json")
    print(
        "  printed bounding box: "
        f"{bbox.xlen:.1f} x {bbox.ylen:.1f} x {bbox.zlen:.1f} mm"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
