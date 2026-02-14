#!/usr/bin/env python3
"""Export roller + wall geometry from FullFuelSimulation into an STL mesh."""

from __future__ import annotations

import argparse
import math
import re
from dataclasses import dataclass, field, replace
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


def inches_vec(x: float, y: float, z: float) -> Tuple[float, float, float]:
    return (x * INCH_TO_METER, y * INCH_TO_METER, z * INCH_TO_METER)


COLLECTOR_PIVOT = inches_vec(0.0, 7.25, 11.937)
COLLECTOR_PIN = inches_vec(0.0, 11.164, 6.501)
EXPANSION_PIN = inches_vec(0.0, 9.405, 1.437)
SHOOTER_PIVOT = inches_vec(0.0, 18.364, -10.465)
COLLECTOR_PIN_OFFSET = (
    COLLECTOR_PIN[0] - COLLECTOR_PIVOT[0],
    COLLECTOR_PIN[1] - COLLECTOR_PIVOT[1],
    COLLECTOR_PIN[2] - COLLECTOR_PIVOT[2],
)
LINKAGE_LENGTH_METERS = math.dist(COLLECTOR_PIN, EXPANSION_PIN)
LINKAGE_LENGTH_METERS_SQ = LINKAGE_LENGTH_METERS * LINKAGE_LENGTH_METERS
VECTOR_LITERAL_OVERRIDES = {
    "COLLECTOR_PIVOT": COLLECTOR_PIVOT,
    "COLLECTOR_PIN": COLLECTOR_PIN,
    "EXPANSION_PIN": EXPANSION_PIN,
}


@dataclass
class Cylinder:
    name: str
    group: str
    center: Tuple[float, float, float]
    axis: str
    radius: float
    half_length: float
    orientation: Tuple[float, float, float, float] = field(default_factory=lambda: (0.0, 0.0, 0.0, 1.0))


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
    compact = cleaned.replace(" ", "")
    distance_match = re.fullmatch(r"(?P<a>\w+)\.distance\((?P<b>\w+)\)", compact)
    if distance_match:
        name_a = distance_match.group('a')
        name_b = distance_match.group('b')
        vec_a = VECTOR_LITERAL_OVERRIDES.get(name_a)
        vec_b = VECTOR_LITERAL_OVERRIDES.get(name_b)
        if vec_a is None or vec_b is None:
            raise ValueError(f"Unknown vector literal in distance(): {expr}")
        return float(math.dist(vec_a, vec_b))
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
    compact = expr.replace(" ", "")
    if expr in vector_constants:
        return vector_constants[expr]
    if ".subtract(" in expr:
        match = re.fullmatch(r"(?P<a>\w+)\.subtract\((?P<b>\w+),newVector3f\(\)\)", compact)
        if not match:
            raise ValueError(f"Unsupported subtract expression: {expr}")
        vec_a = vector_constants.get(match.group('a'))
        vec_b = vector_constants.get(match.group('b'))
        if vec_a is None or vec_b is None:
            raise ValueError(f"Unknown vector reference in expression: {expr}")
        return (
            vec_a[0] - vec_b[0],
            vec_a[1] - vec_b[1],
            vec_a[2] - vec_b[2],
        )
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
        orientation = axis_to_quaternion(axis)
        counters[var_name] = counters.get(var_name, 0) + 1
        label = f"{var_name}_{counters[var_name]:02d}"
        cylinders.append(Cylinder(label, var_name, center, axis, radius, half_length, orientation))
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


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return (x, y, z, w)


def axis_to_quaternion(axis: str) -> Tuple[float, float, float, float]:
    if axis == "x":
        return (0.0, 0.0, 0.0, 1.0)
    if axis == "y":
        return quaternion_from_axis_angle((0.0, 0.0, 1.0), math.pi / 2.0)
    if axis == "z":
        return quaternion_from_axis_angle((0.0, 1.0, 0.0), -math.pi / 2.0)
    raise ValueError(f"Unsupported axis '{axis}'")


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


def calculate_expansion_position(collector_angle: float) -> float:
    cos_angle = math.cos(collector_angle)
    sin_angle = math.sin(collector_angle)

    rotated_y = COLLECTOR_PIN_OFFSET[1] * cos_angle - COLLECTOR_PIN_OFFSET[2] * sin_angle
    rotated_z = COLLECTOR_PIN_OFFSET[1] * sin_angle + COLLECTOR_PIN_OFFSET[2] * cos_angle

    collector_pin_y = COLLECTOR_PIVOT[1] + rotated_y
    collector_pin_z = COLLECTOR_PIVOT[2] + rotated_z

    delta_y = collector_pin_y - EXPANSION_PIN[1]
    delta_z = math.sqrt(max(LINKAGE_LENGTH_METERS_SQ - (delta_y * delta_y), 0.0))

    return collector_pin_z - delta_z - EXPANSION_PIN[2]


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


def vector_add(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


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


def clone_cylinders(cylinders: Sequence[Cylinder]) -> List[Cylinder]:
    return [replace(cyl) for cyl in cylinders]


def clone_boxes(boxes: Sequence[Box]) -> List[Box]:
    return [replace(box) for box in boxes]


def rotate_group_cylinders(
    cylinders: Sequence[Cylinder],
    group: str,
    pivot: Sequence[float],
    axis: Sequence[float],
    angle: float,
) -> None:
    if abs(angle) < 1e-6:
        return
    rotation = quaternion_from_axis_angle(axis, angle)
    for cyl in cylinders:
        if cyl.group != group:
            continue
        relative = vector_sub(cyl.center, pivot)
        rotated = rotate_vector_by_quaternion(relative, rotation)
        cyl.center = vector_add(pivot, rotated)
        cyl.orientation = quaternion_multiply(rotation, cyl.orientation)


def rotate_group_boxes(
    boxes: Sequence[Box],
    group: str,
    pivot: Sequence[float],
    axis: Sequence[float],
    angle: float,
) -> None:
    if abs(angle) < 1e-6:
        return
    rotation = quaternion_from_axis_angle(axis, angle)
    for box in boxes:
        if box.group != group:
            continue
        relative = vector_sub(box.center, pivot)
        rotated = rotate_vector_by_quaternion(relative, rotation)
        box.center = vector_add(pivot, rotated)
        current = euler_to_quaternion(*box.rotation)
        combined = quaternion_multiply(rotation, current)
        box.rotation = quaternion_to_euler_xyz(combined)


def translate_group_boxes(
    boxes: Sequence[Box],
    group: str,
    translation: Sequence[float],
) -> None:
    if translation == (0.0, 0.0, 0.0):
        return
    for box in boxes:
        if box.group != group:
            continue
        box.center = vector_add(box.center, translation)


def build_state(
    cylinders: Sequence[Cylinder],
    boxes: Sequence[Box],
    collector_angle: float,
    hood_angle: float,
) -> Tuple[List[Cylinder], List[Box]]:
    state_cylinders = clone_cylinders(cylinders)
    state_boxes = clone_boxes(boxes)
    rotate_group_cylinders(state_cylinders, "collectorRollers", COLLECTOR_PIVOT, (1.0, 0.0, 0.0), collector_angle)
    rotate_group_boxes(state_boxes, "shooterMoveableHood", SHOOTER_PIVOT, (1.0, 0.0, 0.0), hood_angle)
    extension = calculate_expansion_position(collector_angle)
    translate_group_boxes(state_boxes, "expandingWalls", (0.0, 0.0, extension))
    return state_cylinders, state_boxes


def transform_vertex(vertex: Tuple[float, float, float], orientation: Tuple[float, float, float, float], translation: Tuple[float, float, float]) -> Tuple[float, float, float]:
    rotated = rotate_vector_by_quaternion(vertex, orientation)
    return rotated[0] + translation[0], rotated[1] + translation[1], rotated[2] + translation[2]


def cylinder_facets(
    cyl: Cylinder,
    segments: int,
) -> Iterable[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]]:
    radius = cyl.radius
    half = cyl.half_length
    top_center = (half, 0.0, 0.0)
    bottom_center = (-half, 0.0, 0.0)

    for idx in range(segments):
        angle1 = 2.0 * math.pi * idx / segments
        angle2 = 2.0 * math.pi * (idx + 1) / segments
        cos1, sin1 = math.cos(angle1), math.sin(angle1)
        cos2, sin2 = math.cos(angle2), math.sin(angle2)

        b1 = (-half, radius * cos1, radius * sin1)
        b2 = (-half, radius * cos2, radius * sin2)
        t1 = (half, radius * cos1, radius * sin1)
        t2 = (half, radius * cos2, radius * sin2)

        # Side quads (two triangles)
        local_tris = [
            (b1, t1, t2),
            (b1, t2, b2),
            (bottom_center, b2, b1),
            (top_center, t1, t2),
        ]

        for tri in local_tris:
            v1 = transform_vertex(tri[0], cyl.orientation, cyl.center)
            v2 = transform_vertex(tri[1], cyl.orientation, cyl.center)
            v3 = transform_vertex(tri[2], cyl.orientation, cyl.center)
            normal = normalize(vector_cross(vector_sub(v2, v1), vector_sub(v3, v1)))
            yield normal, v1, v2, v3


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
    parser.add_argument(
        "--collector-angle-deg",
        type=float,
        default=0.0,
        help="Collector rotation angle (degrees, matches FullFuelSimulation input).",
    )
    parser.add_argument(
        "--hood-angle-deg",
        type=float,
        default=0.0,
        help="Movable shooter hood rotation angle (degrees).",
    )
    parser.add_argument(
        "--skip-extra-view",
        action="store_true",
        help="Disable the automatic extended-state STL (collector 138°, hood -30°).",
    )
    parser.add_argument(
        "--extra-output",
        type=Path,
        default=None,
        help="Output path for the extended-state STL (defaults to *_extended.stl).",
    )
    parser.add_argument(
        "--extra-manifest",
        type=Path,
        default=None,
        help="Manifest path for the extended-state CSV (defaults to *_extended.csv).",
    )
    parser.add_argument(
        "--extra-collector-angle-deg",
        type=float,
        default=138.0,
        help="Collector angle (degrees) for the extended-state STL.",
    )
    parser.add_argument(
        "--extra-hood-angle-deg",
        type=float,
        default=-30.0,
        help="Movable hood angle (degrees) for the extended-state STL.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    java_source = args.java.read_text(encoding='utf-8')
    constants = parse_constants(java_source)
    vector_constants = parse_vector_constants(java_source, constants)
    cylinders = parse_cylinders(java_source, constants, vector_constants)
    boxes = parse_walls(java_source, constants, vector_constants)
    collector_angle = math.radians(args.collector_angle_deg)
    hood_angle = math.radians(args.hood_angle_deg)
    state_cylinders, state_boxes = build_state(cylinders, boxes, collector_angle, hood_angle)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.manifest.parent.mkdir(parents=True, exist_ok=True)
    unit_scale = UNIT_SCALES[args.units]
    write_stl(state_cylinders, state_boxes, args.output, args.segments, unit_scale)
    write_manifest(state_cylinders, state_boxes, args.manifest, unit_scale, args.units)
    print(f"Wrote {len(state_cylinders)} cylinders and {len(state_boxes)} boxes to {args.output} ({args.units})")
    print(f"CSV manifest: {args.manifest}")
    if not args.skip_per_part:
        count = write_group_stls(state_cylinders, state_boxes, args.per_part_dir, args.segments, unit_scale)
        print(f"Wrote {count} per-set STL files to {args.per_part_dir}")
    if not args.skip_extra_view:
        extra_output = args.extra_output
        if extra_output is None:
            extra_output = args.output.with_name(f"{args.output.stem}_extended{args.output.suffix}")
        extra_output.parent.mkdir(parents=True, exist_ok=True)
        extra_manifest = args.extra_manifest
        if extra_manifest is None:
            extra_manifest = args.manifest.with_name(f"{args.manifest.stem}_extended{args.manifest.suffix}")
        extra_collector_angle = math.radians(args.extra_collector_angle_deg)
        extra_hood_angle = math.radians(args.extra_hood_angle_deg)
        extra_cylinders, extra_boxes = build_state(cylinders, boxes, extra_collector_angle, extra_hood_angle)
        write_stl(extra_cylinders, extra_boxes, extra_output, args.segments, unit_scale)
        if extra_manifest:
            extra_manifest.parent.mkdir(parents=True, exist_ok=True)
            write_manifest(extra_cylinders, extra_boxes, extra_manifest, unit_scale, args.units)
        print(
            f"Wrote extended-state STL to {extra_output} "
            f"(collector {args.extra_collector_angle_deg}°, hood {args.extra_hood_angle_deg}°)"
        )
        if extra_manifest:
            print(f"Extended CSV manifest: {extra_manifest}")


if __name__ == "__main__":
    main()
