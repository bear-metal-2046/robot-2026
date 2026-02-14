#!/usr/bin/env python3
"""
Generate an STL file of all collision shapes from FullFuelSimulation.java
so they can be visualized in Inventor (or any CAD tool).

Units: INCHES (select inches when importing into Inventor)
Coordinate system: +X right, +Y up, +Z forward (same as the simulation)
"""

import math
import struct

# ─── Dimensions (inches) ───────────────────────────────────────────────

# Radii
COLLECTOR_RADIUS       = 1.0
COLLECTOR_SMALLER_RAD  = 0.625
HOPPER_RADIUS          = 0.625
INDEXER_RADIUS         = 1.0
INDEXER_SMALLER_RAD    = 0.825
INDEXER_FLAPPER_RAD    = 2.5
CORNER_RADIUS          = 1.125
SHOOTER_RADIUS         = 2.0

# Heights (full height of each cylinder as passed to CylinderCollisionShape)
COLLECTOR_LENGTH     = 22.74474 / 2.0
HOPPER_SHORT_LENGTH  = 15.72571 / 2.0
HOPPER_LONG_LENGTH   = 26.72571 / 2.0
FLAPPER_LENGTH       = 14.88000 / 2.0
INDEXER_LENGTH       = 11.78758 / 2.0
CORNER_LENGTH        =  2.980   / 2.0
SHOOTER_LENGTH       = 11.81250 / 2.0

# Wall constants
WALL_HALF_THICKNESS   = 0.125 / 2.0
WALL_HALF_HEIGHT      = 16.0  / 2.0
SIDE_WALL_HALF_LENGTH = 27.0  / 2.0
FRONT_WALL_LENGTH     = 27.0  / 2.0
TOP_OF_WALLS          = 21.375
MOVEABLE_SIDE_WALL_HALF_LENGTH = 19.561 / 2.0
MOVEABLE_FRONT_WALL_HALF_LENGTH = 25.963 / 2.0
MOVEABLE_FRONT_WALL_POSITION_Z = 13.358
MOVEABLE_WALL_HALF_HEIGHT = 12.688 / 2.0

# Axis constants
AXIS_X = 0
AXIS_Y = 1
AXIS_Z = 2

# Linkage / hood constants (inches, matches FullFuelSimulation.java source values)
COLLECTOR_PIVOT = (0.0, 7.25, 11.937)
COLLECTOR_PIN = (0.0, 11.164, 6.501)
EXPANSION_PIN = (0.0, 9.405, 1.437)
SHOOTER_PIVOT = (0.0, 18.364, -10.465)
SHOOTER_HOOD_RADIUS = 7.285
SHOOTER_HOOD_PANEL_HALF_THICKNESS = WALL_HALF_THICKNESS
SHOOTER_HOOD_SEGMENTS = 9
SHOOTER_HOOD_ARC_SWEEP_DEG = 30.0
SHOOTER_LENGTH_HALF = 11.81250 / 2.0

# ─── Shape definitions ─────────────────────────────────────────────────

# Each roller: (name, radius, height, (x, y, z), axis)
rollers = [
    # ── Collector ──
    ("collector_top",        COLLECTOR_RADIUS,      COLLECTOR_LENGTH, (0, 15.815, 4.175),  AXIS_X),
    ("collector_bot1",       COLLECTOR_RADIUS,      COLLECTOR_LENGTH, (0, 15.930, 11.643), AXIS_X),
    ("collector_bot2",       COLLECTOR_SMALLER_RAD, COLLECTOR_LENGTH, (0, 10.400, 8.757),  AXIS_X),

    # ── Hopper (back) ──
    ("hopper_back1",         HOPPER_RADIUS, HOPPER_SHORT_LENGTH, (0, 4.616, -3.204),  AXIS_X),
    ("hopper_back2",         HOPPER_RADIUS, HOPPER_SHORT_LENGTH, (0, 4.768, -1.756),  AXIS_X),

    # ── Hopper (middle) ──
    ("hopper_mid1",          HOPPER_RADIUS, HOPPER_LONG_LENGTH,  (0, 4.972,  0.202),  AXIS_X),
    ("hopper_mid2",          HOPPER_RADIUS, HOPPER_LONG_LENGTH,  (0, 5.175,  2.122),  AXIS_X),
    ("hopper_mid3",          HOPPER_RADIUS, HOPPER_LONG_LENGTH,  (0, 5.379,  4.077),  AXIS_X),

    # ── Hopper (front) ──
    ("hopper_front1",        HOPPER_RADIUS, HOPPER_SHORT_LENGTH, (0, 5.583,  5.996),  AXIS_X),
    ("hopper_front2",        HOPPER_RADIUS, HOPPER_SHORT_LENGTH, (0, 5.735,  7.454),  AXIS_X),
    ("hopper_front3",        HOPPER_RADIUS, HOPPER_SHORT_LENGTH, (0, 5.887,  8.902),  AXIS_X),
    ("hopper_front4",        HOPPER_RADIUS, HOPPER_SHORT_LENGTH, (0, 6.039, 10.350),  AXIS_X),
    ("hopper_front5",        HOPPER_RADIUS, HOPPER_SHORT_LENGTH, (0, 6.191, 11.798),  AXIS_X),

    # ── Indexer (back) ──
    ("indexer_back1",        INDEXER_RADIUS,      INDEXER_LENGTH,  (0,  4.938, -7.368),  AXIS_X),
    ("indexer_back2",        INDEXER_RADIUS,      INDEXER_LENGTH,  (0,  6.565, -9.831),  AXIS_X),
    ("indexer_back3",        INDEXER_RADIUS,      INDEXER_LENGTH,  (0,  9.020, -11.470), AXIS_X),
    ("indexer_back4",        INDEXER_RADIUS,      INDEXER_LENGTH,  (0, 11.919, -12.028), AXIS_X),
    ("indexer_back5",        INDEXER_RADIUS,      INDEXER_LENGTH,  (0, 14.973, -11.258), AXIS_X),

    # ── Indexer (front) ──
    ("indexer_front1",       INDEXER_RADIUS,      INDEXER_LENGTH,  (0, 11.852, -4.570),  AXIS_X),
    ("indexer_front2",       INDEXER_SMALLER_RAD, INDEXER_LENGTH,  (0, 13.653, -3.783),  AXIS_X),

    # ── Indexer flapper ──
    ("indexer_flapper",      INDEXER_FLAPPER_RAD, FLAPPER_LENGTH,  (0, 13.869,  0.157),  AXIS_X),

    # ── Corner rollers (vertical, Y-axis) ──
    ("corner_left1",         CORNER_RADIUS, CORNER_LENGTH, (-12.275,  7.3625, -1.2625), AXIS_Y),
    ("corner_left2",         CORNER_RADIUS, CORNER_LENGTH, (-10.3125, 7.3625, -2.747),  AXIS_Y),
    ("corner_right1",        CORNER_RADIUS, CORNER_LENGTH, ( 10.3125, 7.3625, -2.747),  AXIS_Y),
    ("corner_right2",        CORNER_RADIUS, CORNER_LENGTH, ( 12.275,  7.3625, -1.2625), AXIS_Y),

    # ── Shooter ──
    ("shooter",              SHOOTER_RADIUS, SHOOTER_LENGTH, (0, 18.364, -10.465), AXIS_X),
]

# Each wall: (name, (half_x, half_y, half_z), (cx, cy, cz))
stationary_walls = [
    ("left_wall",
     (WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH),
     (-FRONT_WALL_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0.0)),
    ("right_wall",
     (WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH),
     ( FRONT_WALL_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0.0)),
]

expanding_walls = [
    ("exp_front_wall",
     (MOVEABLE_FRONT_WALL_HALF_LENGTH, MOVEABLE_WALL_HALF_HEIGHT, WALL_HALF_THICKNESS),
     (0.0, TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_FRONT_WALL_POSITION_Z)),
    ("exp_left_wall",
     (WALL_HALF_THICKNESS, MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_SIDE_WALL_HALF_LENGTH),
     (-MOVEABLE_FRONT_WALL_HALF_LENGTH,
      TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT,
      MOVEABLE_FRONT_WALL_POSITION_Z - MOVEABLE_SIDE_WALL_HALF_LENGTH)),
    ("exp_right_wall",
     (WALL_HALF_THICKNESS, MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_SIDE_WALL_HALF_LENGTH),
     (MOVEABLE_FRONT_WALL_HALF_LENGTH,
      TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT,
      MOVEABLE_FRONT_WALL_POSITION_Z - MOVEABLE_SIDE_WALL_HALF_LENGTH)),
]


# ─── Mesh generation ──────────────────────────────────────────────────

def cylinder_triangles(radius, height, center, axis, segments=32):
    """Return list of ((v1,v2,v3), normal) triangles for a cylinder."""
    tris = []
    cx, cy, cz = center
    half = height / 2.0

    for i in range(segments):
        a1 = 2.0 * math.pi * i / segments
        a2 = 2.0 * math.pi * (i + 1) / segments
        cos1, sin1 = math.cos(a1), math.sin(a1)
        cos2, sin2 = math.cos(a2), math.sin(a2)

        if axis == AXIS_X:
            # Circle in YZ plane, extends along X
            b1 = (cx - half, cy + radius * cos1, cz + radius * sin1)
            b2 = (cx - half, cy + radius * cos2, cz + radius * sin2)
            t1 = (cx + half, cy + radius * cos1, cz + radius * sin1)
            t2 = (cx + half, cy + radius * cos2, cz + radius * sin2)
            bc = (cx - half, cy, cz)
            tc = (cx + half, cy, cz)
        elif axis == AXIS_Y:
            # Circle in XZ plane, extends along Y
            b1 = (cx + radius * cos1, cy - half, cz + radius * sin1)
            b2 = (cx + radius * cos2, cy - half, cz + radius * sin2)
            t1 = (cx + radius * cos1, cy + half, cz + radius * sin1)
            t2 = (cx + radius * cos2, cy + half, cz + radius * sin2)
            bc = (cx, cy - half, cz)
            tc = (cx, cy + half, cz)
        else:  # AXIS_Z
            b1 = (cx + radius * cos1, cy + radius * sin1, cz - half)
            b2 = (cx + radius * cos2, cy + radius * sin2, cz - half)
            t1 = (cx + radius * cos1, cy + radius * sin1, cz + half)
            t2 = (cx + radius * cos2, cy + radius * sin2, cz + half)
            bc = (cx, cy, cz - half)
            tc = (cx, cy, cz + half)

        # Side quad (2 tris)
        tris.append((b1, t1, t2))
        tris.append((b1, t2, b2))
        # Bottom cap
        tris.append((bc, b2, b1))
        # Top cap
        tris.append((tc, t1, t2))

    return tris


def box_triangles(half_extents, center):
    """Return list of (v1,v2,v3) triangles for an axis-aligned box."""
    hx, hy, hz = half_extents
    cx, cy, cz = center
    v = [
        (cx - hx, cy - hy, cz - hz),  # 0
        (cx + hx, cy - hy, cz - hz),  # 1
        (cx + hx, cy + hy, cz - hz),  # 2
        (cx - hx, cy + hy, cz - hz),  # 3
        (cx - hx, cy - hy, cz + hz),  # 4
        (cx + hx, cy - hy, cz + hz),  # 5
        (cx + hx, cy + hy, cz + hz),  # 6
        (cx - hx, cy + hy, cz + hz),  # 7
    ]
    faces = [
        (4, 5, 6, 7),  # +Z
        (1, 0, 3, 2),  # -Z
        (5, 1, 2, 6),  # +X
        (0, 4, 7, 3),  # -X
        (7, 6, 2, 3),  # +Y
        (0, 1, 5, 4),  # -Y
    ]
    tris = []
    for f in faces:
        tris.append((v[f[0]], v[f[1]], v[f[2]]))
        tris.append((v[f[0]], v[f[2]], v[f[3]]))
    return tris


def compute_normal(v1, v2, v3):
    ux, uy, uz = v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]
    vx, vy, vz = v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    length = math.sqrt(nx * nx + ny * ny + nz * nz)
    if length > 1e-12:
        return (nx / length, ny / length, nz / length)
    return (0.0, 0.0, 0.0)


def write_binary_stl(filename, all_triangles):
    """Write a binary STL file."""
    with open(filename, 'wb') as f:
        header = b'FullFuelSimulation visualization' + b'\0' * 48
        f.write(header[:80])
        f.write(struct.pack('<I', len(all_triangles)))
        for tri in all_triangles:
            n = compute_normal(*tri)
            f.write(struct.pack('<3f', *n))
            for vertex in tri:
                f.write(struct.pack('<3f', *vertex))
            f.write(struct.pack('<H', 0))
    print(f"Wrote {len(all_triangles)} triangles to {filename}")


def normalize_vector(vec):
    length = math.sqrt(vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2])
    if length == 0.0:
        raise ValueError("Axis vector cannot be zero length")
    return (vec[0] / length, vec[1] / length, vec[2] / length)


def rotate_vector(vec, axis, angle_rad):
    ax, ay, az = normalize_vector(axis)
    cos_a = math.cos(angle_rad)
    sin_a = math.sin(angle_rad)
    dot = vec[0] * ax + vec[1] * ay + vec[2] * az
    cross = (
        ay * vec[2] - az * vec[1],
        az * vec[0] - ax * vec[2],
        ax * vec[1] - ay * vec[0],
    )
    return (
        vec[0] * cos_a + cross[0] * sin_a + ax * dot * (1 - cos_a),
        vec[1] * cos_a + cross[1] * sin_a + ay * dot * (1 - cos_a),
        vec[2] * cos_a + cross[2] * sin_a + az * dot * (1 - cos_a),
    )


def rotate_point(point, pivot, axis, angle_rad):
    offset = (point[0] - pivot[0], point[1] - pivot[1], point[2] - pivot[2])
    rotated = rotate_vector(offset, axis, angle_rad)
    return (pivot[0] + rotated[0], pivot[1] + rotated[1], pivot[2] + rotated[2])


def rotate_triangles(triangles, pivot, axis, angle_rad):
    if abs(angle_rad) < 1e-6:
        return triangles
    rotated = []
    for tri in triangles:
        rotated.append(tuple(rotate_point(vertex, pivot, axis, angle_rad) for vertex in tri))
    return rotated


def oriented_box_triangles(half_extents, center, axis, angle_rad):
    """Generate triangles for a box rotated about an arbitrary axis."""
    base_tris = box_triangles(half_extents, (0.0, 0.0, 0.0))
    rotated_tris = []
    for tri in base_tris:
        rotated = [rotate_point(vertex, (0.0, 0.0, 0.0), axis, angle_rad) for vertex in tri]
        translated = [(vx + center[0], vy + center[1], vz + center[2]) for (vx, vy, vz) in rotated]
        rotated_tris.append(tuple(translated))
    return rotated_tris


COLLECTOR_PIN_OFFSET = (
    COLLECTOR_PIN[0] - COLLECTOR_PIVOT[0],
    COLLECTOR_PIN[1] - COLLECTOR_PIVOT[1],
    COLLECTOR_PIN[2] - COLLECTOR_PIVOT[2],
)
LINKAGE_LENGTH_IN = math.dist(COLLECTOR_PIN, EXPANSION_PIN)
def calculate_expansion_extension(collector_angle_deg):
    """Mirror FullFuelSimulation.calculateExpansionPosition."""
    angle_rad = math.radians(collector_angle_deg)
    cos_a = math.cos(angle_rad)
    sin_a = math.sin(angle_rad)

    rotated_y = COLLECTOR_PIN_OFFSET[1] * cos_a - COLLECTOR_PIN_OFFSET[2] * sin_a
    rotated_z = COLLECTOR_PIN_OFFSET[1] * sin_a + COLLECTOR_PIN_OFFSET[2] * cos_a

    collector_pin_y = COLLECTOR_PIVOT[1] + rotated_y
    collector_pin_z = COLLECTOR_PIVOT[2] + rotated_z

    delta_y = collector_pin_y - EXPANSION_PIN[1]
    delta_z = math.sqrt(max(LINKAGE_LENGTH_IN ** 2 - (delta_y * delta_y), 0.0))

    return collector_pin_z - delta_z - EXPANSION_PIN[2]


COLLECTOR_ROLLER_PREFIXES = ("collector_",)


def generate_rollers(collector_angle_deg):
    """Generate roller geometry with the collector rotated about the pivot axis."""
    collector_angle_rad = math.radians(collector_angle_deg)
    collector_axis = (1.0, 0.0, 0.0)
    tris = []
    for name, radius, height, pos, axis in rollers:
        cyl_tris = cylinder_triangles(radius, height, pos, axis)
        if name.startswith(COLLECTOR_ROLLER_PREFIXES):
            cyl_tris = rotate_triangles(cyl_tris, COLLECTOR_PIVOT, collector_axis, collector_angle_rad)
        tris.extend(cyl_tris)
    return tris


def generate_stationary_walls():
    tris = []
    for name, half_ext, pos in stationary_walls:
        tris.extend(box_triangles(half_ext, pos))
    return tris


def generate_expanding_walls(extension_inches):
    tris = []
    for name, half_ext, pos in expanding_walls:
        shifted = (pos[0], pos[1], pos[2] + extension_inches)
        tris.extend(box_triangles(half_ext, shifted))
    return tris


def generate_curved_wall_segments(angle_offset_deg):
    """Build curved shooter hood panels using box segments."""
    radius_to_center = SHOOTER_HOOD_RADIUS + SHOOTER_HOOD_PANEL_HALF_THICKNESS
    sweep_rad = math.radians(SHOOTER_HOOD_ARC_SWEEP_DEG)
    step = sweep_rad / (SHOOTER_HOOD_SEGMENTS - 1) if SHOOTER_HOOD_SEGMENTS > 1 else 0.0
    half_height = radius_to_center * math.sin(step / 2.0) if step != 0.0 else SHOOTER_HOOD_PANEL_HALF_THICKNESS
    axis = (1.0, 0.0, 0.0)
    offset_rad = math.radians(angle_offset_deg)

    tris = []
    for idx in range(SHOOTER_HOOD_SEGMENTS):
        segment_angle = -sweep_rad / 2.0 + step * idx + offset_rad
        center_offset = rotate_vector((0.0, 0.0, radius_to_center), axis, segment_angle)
        center = (
            SHOOTER_PIVOT[0] + center_offset[0],
            SHOOTER_PIVOT[1] + center_offset[1],
            SHOOTER_PIVOT[2] + center_offset[2],
        )
        tris.extend(oriented_box_triangles(
            (SHOOTER_LENGTH_HALF, half_height, SHOOTER_HOOD_PANEL_HALF_THICKNESS),
            center,
            axis,
            segment_angle))
    return tris


def generate_shooter_hoods(moveable_angle_deg):
    """Generate both fixed and movable shooter hood segments."""
    tris = []
    tris.extend(generate_curved_wall_segments(0.0))  # fixed hood
    tris.extend(generate_curved_wall_segments(moveable_angle_deg))  # movable hood
    return tris


def build_geometry(collector_angle_deg, moveable_hood_angle_deg):
    extension = calculate_expansion_extension(collector_angle_deg)
    tris = []
    tris.extend(generate_rollers(collector_angle_deg))
    tris.extend(generate_stationary_walls())
    tris.extend(generate_expanding_walls(extension))
    tris.extend(generate_shooter_hoods(moveable_hood_angle_deg))
    return tris


# ─── Main ──────────────────────────────────────────────────────────────

if __name__ == '__main__':
    print("Generating base (stowed) geometry...")
    base_tris = build_geometry(collector_angle_deg=0.0, moveable_hood_angle_deg=0.0)
    write_binary_stl("fuel_sim_shapes.stl", base_tris)

    print("\nGenerating extended geometry (collector 138 deg, hood -30 deg)...")
    deployed_tris = build_geometry(collector_angle_deg=138.0, moveable_hood_angle_deg=-30.0)
    write_binary_stl("fuel_sim_shapes_extended.stl", deployed_tris)

    print("\nDone! Open both 'fuel_sim_shapes.stl' and 'fuel_sim_shapes_extended.stl' in Inventor (units: INCHES) to compare the assemblies.")
