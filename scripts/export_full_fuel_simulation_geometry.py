#!/usr/bin/env python3
"""Export roller + wall geometry from FullFuelSimulation into an STL mesh."""

from __future__ import annotations

import argparse
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
JAVA_FILE = REPO_ROOT / "src/main/java/org/tahomarobotics/robot/sim/FullFuelSimulation.java"
INCH_TO_METER = 0.0254
AXIS_MAP = {"AXIS_X": "x", "AXIS_Y": "y", "AXIS_Z": "z", "0": "x", "1": "y", "2": "z"}
METERS = object()
RADIANS = object()
UNIT_SCALES = {
    "meters": 1.0,
    "centimeters": 100.0,
    "millimeters": 1000.0,
    "inches": 39.37007874015748,
}


@dataclass
class Cylinder:
    name: str
    group: str
    center: Tuple[float, float, float]
    axis: str
    radius: float
    half_length: float


@dataclass
class Box:
    name: str
    group: str
    center: Tuple[float, float, float]
    half_extents: Tuple[float, float, float]
    rotation: Tuple[float, float, float]


def inches_to_meters(value: float) -> float:
    return value * INCH_TO_METER


def sanitize_numeric(expr: str) -> str:
    return re.sub(r"(?<=\d)[dDfF]", "", expr)


def split_args(argument_block: str) -> List[str]:
    args: List[str] = []
    current: List[str] = []
    depth = 0
    for char in argument_block:
        if char == ',' and depth == 0:
            args.append(''.join(current).strip())
            current = []
            continue
        if char in '([':
            depth += 1
        elif char in ')]':
            depth -= 1
        current.append(char)
    if current:
        args.append(''.join(current).strip())
    return args


class _InchesHelper:
    class _Value:
        def __init__(self, raw: float):
            self.raw = raw

        def _in(self, unit: object) -> float:
            if unit is METERS:
                return inches_to_meters(self.raw)
            raise ValueError("Unsupported unit for Inches conversion")

    def of(self, value: float) -> "_InchesHelper._Value":
        return _InchesHelper._Value(value)


INCHES = _InchesHelper()


class _DegreesHelper:
    class _Value:
        def __init__(self, raw: float):
            self.raw = raw

        def _in(self, unit: object) -> float:
            if unit is RADIANS:
                return math.radians(self.raw)
            raise ValueError("Unsupported unit for Degrees conversion")

    def of(self, value: float) -> "_DegreesHelper._Value":
        return _DegreesHelper._Value(value)


DEGREES = _DegreesHelper()


def eval_expression(expr: str, constants: dict[str, float]) -> float:
    cleaned = expr.strip()
    cleaned = cleaned.replace("(float)", "").replace("(double)", "")
    cleaned = sanitize_numeric(cleaned)
    cleaned = cleaned.replace(".in(", "._in(")
    cleaned = cleaned.replace("Units.inchesToMeters", "_units_inches_to_meters")
    env = {
        **constants,
        "Inches": INCHES,
        "Meters": METERS,
        "Degrees": DEGREES,
        "Radians": RADIANS,
        "_units_inches_to_meters": lambda value: inches_to_meters(float(value)),
    }
    return float(eval(cleaned, {"__builtins__": None}, env))


def parse_constants(java_source: str) -> dict[str, float]:
    constants: dict[str, float] = {}
    pattern = re.compile(
        r"private static final (?:float|double|int)\s+(?P<name>\w+)\s*=\s*(?P<expr>[^;]+);"
    )
    for match in pattern.finditer(java_source):
        name = match.group('name')
        expr = match.group('expr')
        constants[name] = eval_expression(expr, constants)
    return constants


def parse_vector_constants(java_source: str, constants: dict[str, float]) -> dict[str, Tuple[float, float, float]]:
    vectors: dict[str, Tuple[float, float, float]] = {}
    pattern = re.compile(
        r"private static final Vector3f\s+(?P<name>\w+)\s*=\s*(?P<expr>[^;]+);"
    )
    for match in pattern.finditer(java_source):
        name = match.group('name')
        expr = match.group('expr').strip()
        vectors[name] = parse_vector(expr, constants, vectors)
    return vectors


def parse_inch_vector(
    expr: str,
    constants: dict[str, float],
    vector_constants: dict[str, Tuple[float, float, float]] | None = None,
) -> Tuple[float, float, float]:
    call = expr.strip()
    if vector_constants and call in vector_constants:
        return vector_constants[call]
    idx = call.find("inchesToMeters")
    if idx == -1:
        raise ValueError(f"Expected inchesToMeters(...) call, got {expr}")
    call = call[idx:]
    inside = call[call.index('(') + 1 : call.rindex(')')]
    values = [inches_to_meters(eval_expression(part, constants)) for part in split_args(inside)]
    if len(values) != 3:
        raise ValueError(f"Expected 3 entries inside inchesToMeters(...), got {values}")
    return values[0], values[1], values[2]


def resolve_value(expr: str, constants: dict[str, float]) -> float:
    key = expr.strip()
    if key in constants:
        return constants[key]
    return eval_expression(key, constants)


def parse_vector(
    expr: str,
    constants: dict[str, float],
    vector_constants: dict[str, Tuple[float, float, float]],
) -> Tuple[float, float, float]:
    expr = expr.strip()
    if expr in vector_constants:
        return vector_constants[expr]
    if "inchesToMeters" in expr:
        return parse_inch_vector(expr, constants)
    if expr in {"Vector3f.ZERO"}:
        return (0.0, 0.0, 0.0)
    if expr.startswith("Vector3f.UNIT_"):
        unit = expr.split("_")[-1]
        if unit == "X":
            return (1.0, 0.0, 0.0)
        if unit == "Y":
            return (0.0, 1.0, 0.0)
        if unit == "Z":
            return (0.0, 0.0, 1.0)
    if expr.startswith("new Vector3f"):
        inside = expr[expr.index('(') + 1 : expr.rindex(')')]
        values = [eval_expression(part, constants) for part in split_args(inside)]
        if len(values) != 3:
            raise ValueError(f"Expected 3 entries inside Vector3f(...), got {values}")
        return values[0], values[1], values[2]
    if expr in {"Vector3f.UNIT_XYZ"}:
        raise ValueError("Unsupported Vector3f constant")
    raise ValueError(f"Unsupported vector expression: {expr}")


def parse_cylinders(
    java_source: str,
    constants: dict[str, float],
    vector_constants: dict[str, Tuple[float, float, float]],
) -> List[Cylinder]:
    pattern = re.compile(r"(?P<var>\w+)\.addRoller\((?P<args>[^;]+)\);")
    counters: dict[str, int] = {}
    cylinders: List[Cylinder] = []
    for match in pattern.finditer(java_source):
        var_name = match.group('var')
        args = split_args(match.group('args'))
        if len(args) < 4:
            continue
        radius = resolve_value(args[0], constants)
        half_length = resolve_value(args[1], constants)
        center = parse_inch_vector(args[2], constants, vector_constants)
        axis_token = args[3].strip()
        axis = AXIS_MAP.get(axis_token)
        if axis is None:
            raise ValueError(f"Unsupported axis token: {axis_token}")
        counters[var_name] = counters.get(var_name, 0) + 1
        label = f"{var_name}_{counters[var_name]:02d}"
        cylinders.append(Cylinder(label, var_name, center, axis, radius, half_length))
    return cylinders


def parse_straight_walls(
    java_source: str,
    constants: dict[str, float],
    vector_constants: dict[str, Tuple[float, float, float]],
    counters: dict[str, int],
) -> List[Box]:
    pattern = re.compile(r"(?P<var>\w+)\.addWall\((?P<args>[^;]+)\);")
    boxes: List[Box] = []
    for match in pattern.finditer(java_source):
        var_name = match.group('var')
        args = split_args(match.group('args'))
        if len(args) not in (2, 3):
            continue
        half_extents = parse_inch_vector(args[0], constants, vector_constants)
        center = parse_inch_vector(args[1], constants, vector_constants)
        rotation = parse_vector(args[2], constants, vector_constants) if len(args) == 3 else (0.0, 0.0, 0.0)
        counters[var_name] = counters.get(var_name, 0) + 1
        label = f"{var_name}_{counters[var_name]:02d}"
        boxes.append(Box(label, var_name, center, half_extents, rotation))
    return boxes


def quaternion_from_axis_angle(axis: Sequence[float], angle: float) -> Tuple[float, float, float, float]:
    ax, ay, az = normalize(axis)
    half = angle / 2.0
    sin_half = math.sin(half)
    return (ax * sin_half, ay * sin_half, az * sin_half, math.cos(half))


def quaternion_multiply(q1: Tuple[float, float, float, float], q2: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quaternion_conjugate(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    x, y, z, w = q
    return (-x, -y, -z, w)


def rotate_vector_by_quaternion(vec: Sequence[float], quat: Tuple[float, float, float, float]) -> Tuple[float, float, float]:
    v_quat = (vec[0], vec[1], vec[2], 0.0)
    rotated = quaternion_multiply(quaternion_multiply(quat, v_quat), quaternion_conjugate(quat))
    return rotated[0], rotated[1], rotated[2]


def quaternion_to_euler_xyz(q: Tuple[float, float, float, float]) -> Tuple[float, float, float]:
    x, y, z, w = q
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def _auto_curved_half_height(
    inner_radius: float,
    half_thickness: float,
    segments: int,
    arc_sweep: float,
) -> float:
    if segments <= 0:
        return 0.0
    segment_angle = arc_sweep if segments == 1 else arc_sweep / (segments - 1)
    radius_to_center = inner_radius + half_thickness
    return radius_to_center * math.sin(segment_angle / 2.0)


def parse_curved_walls(
    java_source: str,
    constants: dict[str, float],
    vector_constants: dict[str, Tuple[float, float, float]],
    counters: dict[str, int],
) -> List[Box]:
    pattern = re.compile(r"(?P<var>\w+)\.addCurvedWall\((?P<args>[^;]+)\);")
    boxes: List[Box] = []
    for match in pattern.finditer(java_source):
        var_name = match.group('var')
        args = split_args(match.group('args'))
        if len(args) not in (7, 8):
            continue
        pivot = parse_vector(args[0], constants, vector_constants)
        axis = parse_vector(args[1], constants, vector_constants)
        inner_radius = resolve_value(args[2], constants)
        half_width = resolve_value(args[3], constants)
        if len(args) == 8:
            half_height = resolve_value(args[4], constants)
            half_thickness = resolve_value(args[5], constants)
            segments = int(round(resolve_value(args[6], constants)))
            arc_sweep = resolve_value(args[7], constants)
        else:
            half_thickness = resolve_value(args[4], constants)
            segments = int(round(resolve_value(args[5], constants)))
            arc_sweep = resolve_value(args[6], constants)
            half_height = _auto_curved_half_height(
                inner_radius,
                half_thickness,
                segments,
                arc_sweep,
            )

        radius_to_center = inner_radius + half_thickness
        start_angle = -arc_sweep / 2.0
        step = arc_sweep / (segments - 1) if segments > 1 else 0.0

        for idx in range(segments):
            angle = start_angle + step * idx
            quat = quaternion_from_axis_angle(axis, angle)
            radial = rotate_vector_by_quaternion((0.0, 0.0, radius_to_center), quat)
            center = (
                pivot[0] + radial[0],
                pivot[1] + radial[1],
                pivot[2] + radial[2],
            )
            rotation = quaternion_to_euler_xyz(quat)
            counters[var_name] = counters.get(var_name, 0) + 1
            label = f"{var_name}_{counters[var_name]:02d}"
            boxes.append(
                Box(
                    label,
                    var_name,
                    center,
                    (half_width, half_height, half_thickness),
                    rotation,
                )
            )
    return boxes


def parse_walls(
    java_source: str,
    constants: dict[str, float],
    vector_constants: dict[str, Tuple[float, float, float]],
) -> List[Box]:
    counters: dict[str, int] = {}
    boxes = []
    boxes.extend(parse_straight_walls(java_source, constants, vector_constants, counters))
    boxes.extend(parse_curved_walls(java_source, constants, vector_constants, counters))
    return boxes


def vector_sub(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vector_cross(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def normalize(vec: Sequence[float]) -> Tuple[float, float, float]:
    length = math.sqrt(vec[0] ** 2 + vec[1] ** 2 + vec[2] ** 2)
    if length == 0:
        return (0.0, 0.0, 0.0)
    return (vec[0] / length, vec[1] / length, vec[2] / length)


def circle_points(cyl: Cylinder, segments: int) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
    top: List[Tuple[float, float, float]] = []
    bottom: List[Tuple[float, float, float]] = []
    for idx in range(segments):
        angle = 2 * math.pi * idx / segments
        cos_a = math.cos(angle)
        sin_a = math.sin(angle)
        if cyl.axis == 'x':
            top.append((cyl.center[0] + cyl.half_length, cyl.center[1] + cyl.radius * cos_a, cyl.center[2] + cyl.radius * sin_a))
            bottom.append((cyl.center[0] - cyl.half_length, cyl.center[1] + cyl.radius * cos_a, cyl.center[2] + cyl.radius * sin_a))
        elif cyl.axis == 'y':
            top.append((cyl.center[0] + cyl.radius * cos_a, cyl.center[1] + cyl.half_length, cyl.center[2] + cyl.radius * sin_a))
            bottom.append((cyl.center[0] + cyl.radius * cos_a, cyl.center[1] - cyl.half_length, cyl.center[2] + cyl.radius * sin_a))
        else:  # axis z
            top.append((cyl.center[0] + cyl.radius * cos_a, cyl.center[1] + cyl.radius * sin_a, cyl.center[2] + cyl.half_length))
            bottom.append((cyl.center[0] + cyl.radius * cos_a, cyl.center[1] + cyl.radius * sin_a, cyl.center[2] - cyl.half_length))
    return top, bottom


def cap_center(cyl: Cylinder, positive: bool) -> Tuple[float, float, float]:
    offset = cyl.half_length if positive else -cyl.half_length
    if cyl.axis == 'x':
        return (cyl.center[0] + offset, cyl.center[1], cyl.center[2])
    if cyl.axis == 'y':
        return (cyl.center[0], cyl.center[1] + offset, cyl.center[2])
    return (cyl.center[0], cyl.center[1], cyl.center[2] + offset)


def cap_normal(cyl: Cylinder, positive: bool) -> Tuple[float, float, float]:
    direction = 1.0 if positive else -1.0
    if cyl.axis == 'x':
        return (direction, 0.0, 0.0)
    if cyl.axis == 'y':
        return (0.0, direction, 0.0)
    return (0.0, 0.0, direction)


def cylinder_facets(cyl: Cylinder, segments: int) -> Iterable[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]]:
    top, bottom = circle_points(cyl, segments)
    count = len(top)
    for idx in range(count):
        nxt = (idx + 1) % count
        p0 = bottom[idx]
        p1 = top[idx]
        p2 = top[nxt]
        p3 = bottom[nxt]
        normal_side = normalize(vector_cross(vector_sub(p1, p0), vector_sub(p2, p0)))
        yield normal_side, p0, p1, p2
        normal_side = normalize(vector_cross(vector_sub(p2, p0), vector_sub(p3, p0)))
        yield normal_side, p0, p2, p3

    top_center = cap_center(cyl, True)
    bottom_center = cap_center(cyl, False)
    top_normal = cap_normal(cyl, True)
    bottom_normal = cap_normal(cyl, False)
    for idx in range(count):
        nxt = (idx + 1) % count
        yield top_normal, top_center, top[nxt], top[idx]
        yield bottom_normal, bottom_center, bottom[idx], bottom[nxt]


def box_vertices(box: Box) -> List[Tuple[float, float, float]]:
    cx, cy, cz = box.center
    hx, hy, hz = box.half_extents
    rx, ry, rz = box.rotation

    def rotate(point: Tuple[float, float, float]) -> Tuple[float, float, float]:
        x, y, z = point
        if rx != 0.0:
            cosx = math.cos(rx)
            sinx = math.sin(rx)
            y, z = y * cosx - z * sinx, y * sinx + z * cosx
        if ry != 0.0:
            cosy = math.cos(ry)
            siny = math.sin(ry)
            x, z = x * cosy + z * siny, -x * siny + z * cosy
        if rz != 0.0:
            cosz = math.cos(rz)
            sinz = math.sin(rz)
            x, y = x * cosz - y * sinz, x * sinz + y * cosz
        return x, y, z

    local_corners = [
        (-hx, -hy, -hz),
        (hx, -hy, -hz),
        (hx, hy, -hz),
        (-hx, hy, -hz),
        (-hx, -hy, hz),
        (hx, -hy, hz),
        (hx, hy, hz),
        (-hx, hy, hz),
    ]
    verts = []
    for corner in local_corners:
        ox, oy, oz = rotate(corner)
        verts.append((cx + ox, cy + oy, cz + oz))
    return verts


def box_facets(box: Box) -> Iterable[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]]:
    verts = box_vertices(box)
    faces = [
        ((0.0, 0.0, -1.0), (0, 1, 2), (0, 2, 3)),
        ((0.0, 0.0, 1.0), (4, 6, 5), (4, 7, 6)),
        ((-1.0, 0.0, 0.0), (0, 3, 7), (0, 7, 4)),
        ((1.0, 0.0, 0.0), (1, 5, 6), (1, 6, 2)),
        ((0.0, -1.0, 0.0), (0, 4, 5), (0, 5, 1)),
        ((0.0, 1.0, 0.0), (3, 2, 6), (3, 6, 7)),
    ]
    for normal, tri1, tri2 in faces:
        yield normal, verts[tri1[0]], verts[tri1[1]], verts[tri1[2]]
        yield normal, verts[tri2[0]], verts[tri2[1]], verts[tri2[2]]


def scale_vertex(vertex: Tuple[float, float, float], scale: float) -> Tuple[float, float, float]:
    return (vertex[0] * scale, vertex[1] * scale, vertex[2] * scale)


def write_stl(
    cylinders: Sequence[Cylinder],
    boxes: Sequence[Box],
    path: Path,
    segments: int,
    scale: float,
    solid_name: str = "FullFuelSimulation",
) -> None:
    with path.open('w', encoding='ascii') as stl:
        stl.write(f"solid {solid_name}\n")
        for cyl in cylinders:
            for normal, v1, v2, v3 in cylinder_facets(cyl, segments):
                v1s = scale_vertex(v1, scale)
                v2s = scale_vertex(v2, scale)
                v3s = scale_vertex(v3, scale)
                stl.write(f"  facet normal {normal[0]:.6e} {normal[1]:.6e} {normal[2]:.6e}\n")
                stl.write("    outer loop\n")
                stl.write(f"      vertex {v1s[0]:.6e} {v1s[1]:.6e} {v1s[2]:.6e}\n")
                stl.write(f"      vertex {v2s[0]:.6e} {v2s[1]:.6e} {v2s[2]:.6e}\n")
                stl.write(f"      vertex {v3s[0]:.6e} {v3s[1]:.6e} {v3s[2]:.6e}\n")
                stl.write("    endloop\n")
                stl.write("  endfacet\n")
        for box in boxes:
            for normal, v1, v2, v3 in box_facets(box):
                v1s = scale_vertex(v1, scale)
                v2s = scale_vertex(v2, scale)
                v3s = scale_vertex(v3, scale)
                stl.write(f"  facet normal {normal[0]:.6e} {normal[1]:.6e} {normal[2]:.6e}\n")
                stl.write("    outer loop\n")
                stl.write(f"      vertex {v1s[0]:.6e} {v1s[1]:.6e} {v1s[2]:.6e}\n")
                stl.write(f"      vertex {v2s[0]:.6e} {v2s[1]:.6e} {v2s[2]:.6e}\n")
                stl.write(f"      vertex {v3s[0]:.6e} {v3s[1]:.6e} {v3s[2]:.6e}\n")
                stl.write("    endloop\n")
                stl.write("  endfacet\n")
        stl.write(f"endsolid {solid_name}\n")


def write_manifest(
    cylinders: Sequence[Cylinder],
    boxes: Sequence[Box],
    path: Path,
    scale: float,
    units_label: str,
) -> None:
    with path.open('w', encoding='utf-8') as manifest:
        manifest.write("type,name,center_x,center_y,center_z,dim_a,dim_b,dim_c,axis,rot_x,rot_y,rot_z,units\n")
        for cyl in cylinders:
            manifest.write(
                f"cylinder,{cyl.name},{cyl.center[0]*scale:.6f},{cyl.center[1]*scale:.6f},{cyl.center[2]*scale:.6f},{cyl.radius*scale:.6f},{cyl.half_length*scale:.6f},0.000000,{cyl.axis},0.000000,0.000000,0.000000,{units_label}\n"
            )
        for box in boxes:
            manifest.write(
                f"box,{box.name},{box.center[0]*scale:.6f},{box.center[1]*scale:.6f},{box.center[2]*scale:.6f},{box.half_extents[0]*scale:.6f},{box.half_extents[1]*scale:.6f},{box.half_extents[2]*scale:.6f},,{box.rotation[0]:.6f},{box.rotation[1]:.6f},{box.rotation[2]:.6f},{units_label}\n"
            )


def write_group_stls(
    cylinders: Sequence[Cylinder],
    boxes: Sequence[Box],
    directory: Path,
    segments: int,
    scale: float,
) -> int:
    grouped: dict[str, dict[str, List]] = {}
    for cyl in cylinders:
        grouped.setdefault(cyl.group, {"c": [], "b": []})["c"].append(cyl)
    for box in boxes:
        grouped.setdefault(box.group, {"c": [], "b": []})["b"].append(box)
    if not grouped:
        return 0
    directory.mkdir(parents=True, exist_ok=True)
    for group_name, data in grouped.items():
        write_stl(
            data["c"],
            data["b"],
            directory / f"{group_name}.stl",
            segments,
            scale,
            solid_name=group_name,
        )
    return len(grouped)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--java", type=Path, default=JAVA_FILE, help="Path to FullFuelSimulation.java")
    parser.add_argument(
        "--output",
        type=Path,
        default=REPO_ROOT / "build/visualizations/full_fuel_simulation_geometry.stl",
        help="Output STL file",
    )
    parser.add_argument(
        "--manifest",
        type=Path,
        default=REPO_ROOT / "build/visualizations/full_fuel_simulation_geometry.csv",
        help="CSV manifest for quick inspection",
    )
    parser.add_argument(
        "--per-part-dir",
        type=Path,
        default=REPO_ROOT / "build/visualizations/full_fuel_simulation_parts",
        help="Directory for per-set STL files",
    )
    parser.add_argument(
        "--skip-per-part",
        action="store_true",
        help="Disable per-set STL generation",
    )
    parser.add_argument("--segments", type=int, default=48, help="Side facets per cylinder")
    parser.add_argument(
        "--units",
        choices=sorted(UNIT_SCALES.keys()),
        default="meters",
        help="Units to bake into the STL/CSV (controls scale factor)",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    java_source = args.java.read_text(encoding='utf-8')
    constants = parse_constants(java_source)
    vector_constants = parse_vector_constants(java_source, constants)
    cylinders = parse_cylinders(java_source, constants, vector_constants)
    boxes = parse_walls(java_source, constants, vector_constants)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    unit_scale = UNIT_SCALES[args.units]
    write_stl(cylinders, boxes, args.output, args.segments, unit_scale)
    write_manifest(cylinders, boxes, args.manifest, unit_scale, args.units)
    print(f"Wrote {len(cylinders)} cylinders and {len(boxes)} boxes to {args.output} ({args.units})")
    print(f"CSV manifest: {args.manifest}")
    if not args.skip_per_part:
        count = write_group_stls(cylinders, boxes, args.per_part_dir, args.segments, unit_scale)
        print(f"Wrote {count} per-set STL files to {args.per_part_dir}")


if __name__ == "__main__":
    main()
