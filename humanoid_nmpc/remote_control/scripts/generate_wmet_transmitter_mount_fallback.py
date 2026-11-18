#!/usr/bin/env python3
"""Dependency-light STL/SCAD/faceted-STEP fallback for the transmitter mount.

This fallback represents the design as an exact orthogonal cell complex.  It
is used when CadQuery/OpenCascade is unavailable.  The resulting STL is a
single watertight manifold suitable for slicing.  The STEP file is a faceted
BREP (not a parametric feature history); the SCAD source remains the easiest
way to modify the fallback geometry.
"""

from __future__ import annotations

import json
import math
import struct
from collections import Counter
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

from generate_wmet_transmitter_mount import (
    TransmitterMountParameters,
    _dimensions,
)


Box = tuple[float, float, float, float, float, float]
Point = tuple[float, float, float]
Triangle = tuple[Point, Point, Point]


def box(x0, x1, y0, y1, z0, z1) -> Box:
    return tuple(round(float(v), 6) for v in (x0, x1, y0, y1, z0, z1))


def full_mount_csg(p: TransmitterMountParameters):
    d = _dimensions(p)
    additions: list[Box] = []
    cuts: list[Box] = []

    additions.append(box(
        -p.base_width / 2, p.base_width / 2,
        -p.base_length / 2, p.base_length / 2,
        0, p.base_thickness,
    ))

    # Low and tall end rails and their inward upper lips.
    for tall in (False, True):
        inner_y = d["tall_inner_y"] if tall else d["low_inner_y"]
        outer_y = d["tall_outer_y"] if tall else d["low_outer_y"]
        top_z = d["tall_channel_top_z"] if tall else d["low_channel_top_z"]
        lip_z = d["tall_lip_under_z"] if tall else d["low_lip_under_z"]
        y0, y1 = sorted((inner_y, outer_y))
        additions.append(box(
            d["closed_outer_x"], d["open_outer_x"], y0, y1,
            p.base_thickness, top_z,
        ))
        if tall:
            lip_y0, lip_y1 = inner_y - p.lip_overhang, inner_y
        else:
            lip_y0, lip_y1 = inner_y, inner_y + p.lip_overhang
        additions.append(box(
            d["closed_outer_x"], d["open_outer_x"],
            lip_y0, lip_y1, lip_z, lip_z + p.lip_thickness,
        ))

    # Closed stepped -X side and its two height-matched retaining lips.
    low_y0 = -p.transmitter_length / 2.0 - p.end_clearance
    low_y1 = d["transition_y"]
    tall_y0 = d["transition_y"]
    tall_y1 = p.transmitter_length / 2.0 + p.end_clearance
    for y0, y1, top_z, lip_z in (
        (low_y0, low_y1, d["low_channel_top_z"], d["low_lip_under_z"]),
        (tall_y0, tall_y1, d["tall_channel_top_z"], d["tall_lip_under_z"]),
    ):
        additions.append(box(
            d["closed_outer_x"], d["closed_inner_x"], y0, y1,
            p.base_thickness, top_z,
        ))
        additions.append(box(
            d["closed_inner_x"], d["closed_inner_x"] + p.lip_overhang,
            y0, y1, lip_z, lip_z + p.lip_thickness,
        ))

    # Raised stepped arrow pointing toward the tall end.
    for x0, x1, y0, y1 in (
        (-1.0, 1.0, 39.0, 42.0),
        (-2.0, 2.0, 42.0, 43.0),
        (-3.0, 3.0, 43.0, 44.0),
    ):
        additions.append(box(x0, x1, y0, y1, p.base_thickness, p.base_thickness + 0.7))

    # Four 25 mm strap slots.
    for x in (-p.strap_slot_x, p.strap_slot_x):
        for y in (-p.strap_slot_y, p.strap_slot_y):
            cuts.append(box(
                x - p.strap_slot_width / 2.0,
                x + p.strap_slot_width / 2.0,
                y - p.strap_slot_length / 2.0,
                y + p.strap_slot_length / 2.0,
                -0.5,
                p.base_thickness + 0.5,
            ))

    # Square 2.2 mm fallback gate tunnel.  CadQuery output uses a 2.1 mm
    # circular hole; both accept a 1.75 mm filament gate.
    gate = 2.2
    cuts.append(box(
        d["pin_x"] - gate / 2.0,
        d["pin_x"] + gate / 2.0,
        d["low_outer_y"] - 1.0,
        d["tall_outer_y"] + 1.0,
        d["pin_z"] - gate / 2.0,
        d["pin_z"] + gate / 2.0,
    ))
    return additions, cuts


def coupon_csg(p: TransmitterMountParameters):
    d = _dimensions(p)
    length = d["outer_channel_length"] + p.coupon_extra_length
    additions: list[Box] = [box(
        -p.coupon_width / 2, p.coupon_width / 2,
        -length / 2, length / 2,
        0, p.base_thickness,
    )]
    for tall in (False, True):
        inner_y = d["tall_inner_y"] if tall else d["low_inner_y"]
        outer_y = d["tall_outer_y"] if tall else d["low_outer_y"]
        top_z = d["tall_channel_top_z"] if tall else d["low_channel_top_z"]
        lip_z = d["tall_lip_under_z"] if tall else d["low_lip_under_z"]
        y0, y1 = sorted((inner_y, outer_y))
        additions.append(box(
            -p.coupon_width / 2, p.coupon_width / 2,
            y0, y1, p.base_thickness, top_z,
        ))
        if tall:
            lip_y0, lip_y1 = inner_y - p.lip_overhang, inner_y
        else:
            lip_y0, lip_y1 = inner_y, inner_y + p.lip_overhang
        additions.append(box(
            -p.coupon_width / 2, p.coupon_width / 2,
            lip_y0, lip_y1, lip_z, lip_z + p.lip_thickness,
        ))
    return additions, []


def _contains(b: Box, x: float, y: float, z: float) -> bool:
    return b[0] < x < b[1] and b[2] < y < b[3] and b[4] < z < b[5]


def csg_to_triangles(additions: list[Box], cuts: list[Box]) -> list[Triangle]:
    all_boxes = additions + cuts
    xs = sorted({value for b in all_boxes for value in (b[0], b[1])})
    ys = sorted({value for b in all_boxes for value in (b[2], b[3])})
    zs = sorted({value for b in all_boxes for value in (b[4], b[5])})
    filled: set[tuple[int, int, int]] = set()
    for i in range(len(xs) - 1):
        x = (xs[i] + xs[i + 1]) / 2.0
        for j in range(len(ys) - 1):
            y = (ys[j] + ys[j + 1]) / 2.0
            for k in range(len(zs) - 1):
                z = (zs[k] + zs[k + 1]) / 2.0
                if any(_contains(b, x, y, z) for b in additions) and not any(
                    _contains(b, x, y, z) for b in cuts
                ):
                    filled.add((i, j, k))

    triangles: list[Triangle] = []
    directions = [
        ((-1, 0, 0), lambda x0, x1, y0, y1, z0, z1: [
            (x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0)]),
        ((1, 0, 0), lambda x0, x1, y0, y1, z0, z1: [
            (x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)]),
        ((0, -1, 0), lambda x0, x1, y0, y1, z0, z1: [
            (x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)]),
        ((0, 1, 0), lambda x0, x1, y0, y1, z0, z1: [
            (x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)]),
        ((0, 0, -1), lambda x0, x1, y0, y1, z0, z1: [
            (x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)]),
        ((0, 0, 1), lambda x0, x1, y0, y1, z0, z1: [
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]),
    ]
    for i, j, k in filled:
        bounds = (xs[i], xs[i + 1], ys[j], ys[j + 1], zs[k], zs[k + 1])
        for (di, dj, dk), quad_fn in directions:
            if (i + di, j + dj, k + dk) in filled:
                continue
            q = quad_fn(*bounds)
            triangles.append((q[0], q[1], q[2]))
            triangles.append((q[0], q[2], q[3]))
    return triangles


def _normal(triangle: Triangle) -> Point:
    a, b, c = triangle
    u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    v = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    n = (
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    )
    length = math.sqrt(sum(value * value for value in n))
    return tuple(value / length for value in n)


def write_binary_stl(path: Path, triangles: list[Triangle], name: str) -> None:
    header = name.encode("ascii", errors="replace")[:80].ljust(80, b" ")
    with path.open("wb") as stream:
        stream.write(header)
        stream.write(struct.pack("<I", len(triangles)))
        for triangle in triangles:
            values = list(_normal(triangle))
            for vertex in triangle:
                values.extend(vertex)
            stream.write(struct.pack("<12fH", *values, 0))


def validate_mesh(triangles: list[Triangle], name: str) -> dict[str, float]:
    def key(point: Point):
        return tuple(round(value, 6) for value in point)

    edges: Counter = Counter()
    signed_volume = 0.0
    for triangle in triangles:
        a, b, c = triangle
        points = [key(a), key(b), key(c)]
        for index in range(3):
            edge = tuple(sorted((points[index], points[(index + 1) % 3])))
            edges[edge] += 1
        signed_volume += (
            a[0] * (b[1] * c[2] - b[2] * c[1])
            - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
        ) / 6.0
    nonmanifold = sum(count != 2 for count in edges.values())
    if nonmanifold:
        raise RuntimeError(f"{name}: {nonmanifold} mesh edges are not manifold")
    if signed_volume <= 0.0:
        raise RuntimeError(f"{name}: non-positive signed volume {signed_volume}")
    return {
        "triangles": len(triangles),
        "edges": len(edges),
        "signed_volume_mm3": signed_volume,
        "nonmanifold_edges": nonmanifold,
    }


def write_faceted_step(path: Path, triangles: list[Triangle], name: str) -> None:
    vertices: dict[Point, int] = {}
    ordered: list[Point] = []
    for triangle in triangles:
        for point in triangle:
            point = tuple(round(value, 6) for value in point)
            if point not in vertices:
                vertices[point] = len(ordered)
                ordered.append(point)

    lines: list[str] = []
    entity = 1

    def add(value: str) -> int:
        nonlocal entity
        current = entity
        lines.append(f"#{current}={value};")
        entity += 1
        return current

    app = add("APPLICATION_CONTEXT('mechanical design')")
    add(
        "APPLICATION_PROTOCOL_DEFINITION('international standard',"
        f"'automotive_design',2000,#{app})"
    )
    product_context = add(f"PRODUCT_CONTEXT('',#{app},'mechanical')")
    product = add(f"PRODUCT('{name}','{name}','',(#{product_context}))")
    formation = add(f"PRODUCT_DEFINITION_FORMATION('','',#{product})")
    definition_context = add(
        f"PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"
    )
    definition = add(
        f"PRODUCT_DEFINITION('design','',#{formation},#{definition_context})"
    )
    definition_shape = add(f"PRODUCT_DEFINITION_SHAPE('','',#{definition})")
    origin = add("CARTESIAN_POINT('',(0.,0.,0.))")
    zdir = add("DIRECTION('',(0.,0.,1.))")
    xdir = add("DIRECTION('',(1.,0.,0.))")
    axis = add(f"AXIS2_PLACEMENT_3D('',#{origin},#{zdir},#{xdir})")
    length_unit = add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))")
    angle_unit = add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))")
    solid_unit = add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())")
    uncertainty = add(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),"
        f"#{length_unit},'distance_accuracy_value','')"
    )
    context = add(
        "(GEOMETRIC_REPRESENTATION_CONTEXT(3) "
        f"GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty})) "
        f"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length_unit},#{angle_unit},#{solid_unit})) "
        "REPRESENTATION_CONTEXT('',''))"
    )

    point_ids = []
    for x, y, z in ordered:
        point_ids.append(add(f"CARTESIAN_POINT('',({x:.6f},{y:.6f},{z:.6f}))"))

    face_ids = []
    for triangle in triangles:
        ids = [point_ids[vertices[tuple(round(v, 6) for v in point)]] for point in triangle]
        loop = add(f"POLY_LOOP('',(#{ids[0]},#{ids[1]},#{ids[2]}))")
        bound = add(f"FACE_OUTER_BOUND('',#{loop},.T.)")
        face_ids.append(add(f"FACE('',(#{bound}))"))
    shell = add("CLOSED_SHELL('',(" + ",".join(f"#{value}" for value in face_ids) + "))")
    brep = add(f"FACETED_BREP('{name}',#{shell})")
    representation = add(f"SHAPE_REPRESENTATION('',(#{axis},#{brep}),#{context})")
    add(f"SHAPE_DEFINITION_REPRESENTATION(#{definition_shape},#{representation})")

    timestamp = datetime.now(timezone.utc).replace(microsecond=0).isoformat()
    text = "\n".join([
        "ISO-10303-21;",
        "HEADER;",
        "FILE_DESCRIPTION(('Faceted transmitter mount'),'2;1');",
        f"FILE_NAME('{path.name}','{timestamp}',('OpenAI'),(''),'','','');",
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN_CC2'));",
        "ENDSEC;",
        "DATA;",
        *lines,
        "ENDSEC;",
        "END-ISO-10303-21;",
        "",
    ])
    path.write_text(text, encoding="ascii")


def write_scad(path: Path, p: TransmitterMountParameters, mount, coupon) -> None:
    def boxes_source(boxes: list[Box], indent: str = "      ") -> list[str]:
        output = []
        for x0, x1, y0, y1, z0, z1 in boxes:
            output.append(
                f"{indent}translate([{x0:.3f},{y0:.3f},{z0:.3f}]) "
                f"cube([{x1-x0:.3f},{y1-y0:.3f},{z1-z0:.3f}]);"
            )
        return output

    mount_add, mount_cut = mount
    coupon_add, coupon_cut = coupon
    content = [
        "// Auto-generated orthogonal fallback source.",
        "// Set part to \"mount\" or \"coupon\" before rendering/exporting.",
        'part = "mount";',
        "",
        "module mount() {",
        "  difference() {",
        "    union() {",
        *boxes_source(mount_add),
        "    }",
        "    union() {",
        *boxes_source(mount_cut),
        "    }",
        "  }",
        "}",
        "",
        "module coupon() {",
        "  difference() {",
        "    union() {",
        *boxes_source(coupon_add),
        "    }",
        "    union() {",
        *boxes_source(coupon_cut),
        "    }",
        "  }",
        "}",
        "",
        'if (part == "mount") mount(); else coupon();',
        "",
    ]
    path.write_text("\n".join(content), encoding="utf-8")


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    output = root / "assets" / "wmet_transmitter_strap_mount"
    output.mkdir(parents=True, exist_ok=True)
    p = TransmitterMountParameters()
    d = _dimensions(p)
    mount_csg = full_mount_csg(p)
    coupon_data = coupon_csg(p)
    mount_triangles = csg_to_triangles(*mount_csg)
    coupon_triangles = csg_to_triangles(*coupon_data)
    mount_validation = validate_mesh(mount_triangles, "transmitter mount")
    coupon_validation = validate_mesh(coupon_triangles, "fit coupon")

    write_binary_stl(
        output / "wmet_transmitter_strap_mount.stl",
        mount_triangles,
        "WEMT transmitter strap mount",
    )
    write_binary_stl(
        output / "wmet_transmitter_fit_coupon.stl",
        coupon_triangles,
        "WEMT transmitter fit coupon",
    )
    write_faceted_step(
        output / "wmet_transmitter_strap_mount.step",
        mount_triangles,
        "WEMT_transmitter_strap_mount",
    )
    write_faceted_step(
        output / "wmet_transmitter_fit_coupon.step",
        coupon_triangles,
        "WEMT_transmitter_fit_coupon",
    )
    write_scad(
        output / "wmet_transmitter_strap_mount.scad",
        p,
        mount_csg,
        coupon_data,
    )

    manifest = {
        "units": "mm",
        "model": "stepped WEMT transmitter chest-strap mount",
        "generator": "orthogonal watertight fallback",
        "step_representation": "faceted BREP without parametric feature history",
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
            "height_with_uncompressed_foam": d["tall_channel_top_z"] + p.recommended_foam_thickness,
            "recommended_filament_gate_length": d["outer_channel_length"] + 5.0,
        },
        "mesh_validation": {
            "mount": mount_validation,
            "coupon": coupon_validation,
        },
        "printing": {
            "recommended_material": "PETG",
            "prototype_material": "PLA",
            "layer_height": 0.2,
            "perimeters": 4,
            "infill_percent": "30-40",
            "orientation": "flat body-facing base surface on build plate",
            "supports": "none expected; inspect gate-tunnel bridging",
        },
    }
    (output / "parameters.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(f"Generated fallback CAD in {output}")
    print(json.dumps(manifest["mesh_validation"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
