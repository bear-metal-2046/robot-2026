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

# Axis constants
AXIS_X = 0
AXIS_Y = 1
AXIS_Z = 2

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
walls = [
    ("left_wall",
     (WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH),
     (-FRONT_WALL_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0.0)),
    ("right_wall",
     (WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH),
     ( FRONT_WALL_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0.0)),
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


# ─── Main ──────────────────────────────────────────────────────────────

if __name__ == '__main__':
    all_tris = []

    print("Generating rollers...")
    for name, radius, height, pos, axis in rollers:
        tris = cylinder_triangles(radius, height, pos, axis)
        all_tris.extend(tris)
        print(f"  {name:25s}  r={radius:.3f}  h={height:.3f}  pos={pos}  axis={'XYZ'[axis]}  ({len(tris)} tris)")

    print("Generating walls...")
    for name, half_ext, pos in walls:
        tris = box_triangles(half_ext, pos)
        all_tris.extend(tris)
        print(f"  {name:25s}  half={half_ext}  pos={pos}  ({len(tris)} tris)")

    output_file = "fuel_sim_shapes.stl"
    write_binary_stl(output_file, all_tris)
    print(f"\nDone! Open '{output_file}' in Inventor.")
    print("When prompted for units, select INCHES.")
