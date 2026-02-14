#!/usr/bin/env python3
"""
Export FullFuelSimulation geometry into STEP CAD files.
This mirrors scripts/export_full_fuel_simulation_geometry.py but emits B-Rep solids
using CadQuery so the assemblies can be opened directly in Inventor/SolidWorks/etc.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Iterable, List, Sequence

import sys
import math

try:
    import cadquery as cq
except ImportError as exc:  # pragma: no cover - dependency hint
    raise SystemExit(
        "CadQuery is required for STEP export. Install with 'pip install cadquery'."
    ) from exc

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from scripts.export_full_fuel_simulation_geometry import (
    JAVA_FILE,
    UNIT_SCALES,
    Box,
    Cylinder,
    build_state,
    parse_constants,
    parse_cylinders,
    parse_vector_constants,
    parse_walls,
    rotate_vector_by_quaternion,
    euler_to_quaternion,
)


def make_cylinder_solid(cyl: Cylinder, scale: float) -> cq.Solid:
    radius = cyl.radius * scale
    height = 2.0 * cyl.half_length * scale
    center = cq.Vector(*(coord * scale for coord in cyl.center))
    axis_dir = rotate_vector_by_quaternion((1.0, 0.0, 0.0), cyl.orientation)
    direction = cq.Vector(*axis_dir)
    if direction.Length <= 0:
        direction = cq.Vector(1.0, 0.0, 0.0)
    return cq.Solid.makeCylinder(radius, height, center, direction)


def make_box_solid(box: Box, scale: float) -> cq.Solid:
    length = 2.0 * box.half_extents[0] * scale
    width = 2.0 * box.half_extents[1] * scale
    height = 2.0 * box.half_extents[2] * scale
    center = tuple(coord * scale for coord in box.center)
    solid = cq.Solid.makeBox(length, width, height)
    rx, ry, rz = (math.degrees(angle) for angle in box.rotation)
    if abs(rx) > 1e-6:
        solid = solid.rotate((0, 0, 0), (1, 0, 0), rx)
    if abs(ry) > 1e-6:
        solid = solid.rotate((0, 0, 0), (0, 1, 0), ry)
    if abs(rz) > 1e-6:
        solid = solid.rotate((0, 0, 0), (0, 0, 1), rz)
    solid = solid.translate(center)
    return solid


def build_solids(cylinders: Sequence[Cylinder], boxes: Sequence[Box], scale: float) -> List[cq.Solid]:
    solids: List[cq.Solid] = []
    for cyl in cylinders:
        solids.append(make_cylinder_solid(cyl, scale))
    for box in boxes:
        solids.append(make_box_solid(box, scale))
    return solids


def export_compound(solids: Sequence[cq.Solid], output: Path) -> None:
    compound = cq.Compound.makeCompound([solid for solid in solids])
    cq.exporters.export(compound, str(output), exportType="STEP")


def group_solids(
    cylinders: Sequence[Cylinder],
    boxes: Sequence[Box],
    scale: float,
) -> dict[str, List[cq.Solid]]:
    grouped: dict[str, List[cq.Solid]] = {}
    for cyl in cylinders:
        grouped.setdefault(cyl.group, []).append(make_cylinder_solid(cyl, scale))
    for box in boxes:
        grouped.setdefault(box.group, []).append(make_box_solid(box, scale))
    return grouped


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--java", type=Path, default=JAVA_FILE, help="Path to FullFuelSimulation.java")
    parser.add_argument(
        "--output",
        type=Path,
        default=REPO_ROOT / "build/visualizations/full_fuel_simulation_geometry.step",
        help="Base-state STEP output path.",
    )
    parser.add_argument(
        "--per-part-dir",
        type=Path,
        default=REPO_ROOT / "build/visualizations/full_fuel_simulation_parts_step",
        help="Directory for per-set STEP files.",
    )
    parser.add_argument(
        "--skip-per-part",
        action="store_true",
        help="Disable per-set STEP export.",
    )
    parser.add_argument(
        "--units",
        choices=sorted(UNIT_SCALES.keys()),
        default="meters",
        help="Units used inside the STEP (scale factor applied to the simulation data).",
    )
    parser.add_argument(
        "--collector-angle-deg",
        type=float,
        default=0.0,
        help="Collector rotation angle for the base export (degrees).",
    )
    parser.add_argument(
        "--hood-angle-deg",
        type=float,
        default=0.0,
        help="Movable shooter hood rotation angle for the base export (degrees).",
    )
    parser.add_argument(
        "--skip-extra-view",
        action="store_true",
        help="Skip the extended-state export (collector 138°, hood -30° by default).",
    )
    parser.add_argument(
        "--extra-output",
        type=Path,
        default=None,
        help="STEP path for the extended-state export (defaults to *_extended.step).",
    )
    parser.add_argument(
        "--extra-collector-angle-deg",
        type=float,
        default=138.0,
        help="Collector angle for the extended-state export (degrees).",
    )
    parser.add_argument(
        "--extra-hood-angle-deg",
        type=float,
        default=-30.0,
        help="Movable hood angle for the extended-state export (degrees).",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    java_source = args.java.read_text(encoding='utf-8')
    constants = parse_constants(java_source)
    vector_constants = parse_vector_constants(java_source, constants)
    cylinders = parse_cylinders(java_source, constants, vector_constants)
    boxes = parse_walls(java_source, constants, vector_constants)
    unit_scale = UNIT_SCALES[args.units]

    collector_angle = math.radians(args.collector_angle_deg)
    hood_angle = math.radians(args.hood_angle_deg)
    state_cylinders, state_boxes = build_state(cylinders, boxes, collector_angle, hood_angle)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    solids = build_solids(state_cylinders, state_boxes, unit_scale)
    export_compound(solids, args.output)
    print(f"Wrote STEP assembly to {args.output}")

    if not args.skip_per_part:
        per_part_dir = args.per_part_dir
        per_part_dir.mkdir(parents=True, exist_ok=True)
        grouped = group_solids(state_cylinders, state_boxes, unit_scale)
        for name, group_solids_list in grouped.items():
            export_compound(group_solids_list, per_part_dir / f"{name}.step")
        print(f"Wrote {len(grouped)} per-set STEP files to {per_part_dir}")

    if not args.skip_extra_view:
        extra_output = args.extra_output
        if extra_output is None:
            extra_output = args.output.with_name(f"{args.output.stem}_extended{args.output.suffix}")
        extra_output.parent.mkdir(parents=True, exist_ok=True)

        extra_collector_angle = math.radians(args.extra_collector_angle_deg)
        extra_hood_angle = math.radians(args.extra_hood_angle_deg)
        extra_cylinders, extra_boxes = build_state(cylinders, boxes, extra_collector_angle, extra_hood_angle)
        extra_solids = build_solids(extra_cylinders, extra_boxes, unit_scale)
        export_compound(extra_solids, extra_output)
        print(
            f"Wrote extended-state STEP to {extra_output} "
            f"(collector {args.extra_collector_angle_deg}°, hood {args.extra_hood_angle_deg}°)"
        )


if __name__ == "__main__":
    main()
