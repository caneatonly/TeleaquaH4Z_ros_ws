#!/usr/bin/env python3
"""
Generate low-detail Teleh4z placeholder OBJ meshes.

These meshes are only for environment smoke tests when the real Teleh4z CAD
resources are not available. Do not use them for dynamics validation results.
"""

from __future__ import annotations

import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DATA_DIR = ROOT / "Tests" / "Data"


def normal(a, b, c):
    ux, uy, uz = (b[i] - a[i] for i in range(3))
    vx, vy, vz = (c[i] - a[i] for i in range(3))
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    length = math.sqrt(nx * nx + ny * ny + nz * nz)
    if length <= 1e-12:
        return (0.0, 0.0, 1.0)
    return (nx / length, ny / length, nz / length)


def write_obj(path: Path, triangles):
    vertices = []
    normals = []
    faces = []

    for tri in triangles:
        n = normal(*tri)
        face = []
        for vertex in tri:
            vertices.append(vertex)
            normals.append(n)
            face.append(len(vertices))
        faces.append(face)

    with path.open("w", encoding="utf-8") as f:
        f.write("# Placeholder OBJ generated for Stonefish smoke tests\n")
        f.write("# Replace with real Teleh4z meshes for experiments\n\n")
        for x, y, z in vertices:
            f.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        f.write("\n")
        for x, y, z in normals:
            f.write(f"vn {x:.6f} {y:.6f} {z:.6f}\n")
        f.write("\n")
        for a, b, c in faces:
            f.write(f"f {a}//{a} {b}//{b} {c}//{c}\n")


def box(width, depth, height):
    x = width / 2.0
    y = depth / 2.0
    z = height / 2.0
    v = {
        "nbl": (-x, -y, -z),
        "nbr": (x, -y, -z),
        "ntl": (-x, y, -z),
        "ntr": (x, y, -z),
        "fbl": (-x, -y, z),
        "fbr": (x, -y, z),
        "ftl": (-x, y, z),
        "ftr": (x, y, z),
    }
    quads = [
        ("nbl", "ntl", "ntr", "nbr"),
        ("fbl", "fbr", "ftr", "ftl"),
        ("nbl", "fbl", "ftl", "ntl"),
        ("nbr", "ntr", "ftr", "fbr"),
        ("ntl", "ftl", "ftr", "ntr"),
        ("nbl", "nbr", "fbr", "fbl"),
    ]
    triangles = []
    for a, b, c, d in quads:
        triangles.append((v[a], v[b], v[c]))
        triangles.append((v[a], v[c], v[d]))
    return triangles


def cylinder(radius, length, segments=24, axis="x"):
    triangles = []

    def point(offset, angle):
        r1 = radius * math.cos(angle)
        r2 = radius * math.sin(angle)
        if axis == "x":
            return (offset, r1, r2)
        if axis == "y":
            return (r1, offset, r2)
        return (r1, r2, offset)

    def center(offset):
        if axis == "x":
            return (offset, 0.0, 0.0)
        if axis == "y":
            return (0.0, offset, 0.0)
        return (0.0, 0.0, offset)

    a_offset = -length / 2.0
    b_offset = length / 2.0
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * (i + 1) / segments
        p0 = point(a_offset, a0)
        p1 = point(a_offset, a1)
        p2 = point(b_offset, a0)
        p3 = point(b_offset, a1)
        triangles.append((p0, p2, p3))
        triangles.append((p0, p3, p1))
        triangles.append((center(a_offset), p1, p0))
        triangles.append((center(b_offset), p2, p3))

    return triangles


def propeller():
    triangles = []
    triangles.extend(cylinder(0.018, 0.025, 16, axis="x"))
    blade = box(0.012, 0.18, 0.012)
    triangles.extend(blade)
    triangles.extend(tuple((x, -z, y) for x, y, z in tri) for tri in blade)
    return triangles


def main():
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    meshes = {
        "teleh4z_body.obj": box(0.42, 0.16, 0.12),
        "teleh4z_body_simple.obj": box(0.42, 0.16, 0.12),
        "teleh4z_buoyancy_shell.obj": box(0.34, 0.20, 0.10),
        "teleh4z_buoyancy_shell_simple.obj": box(0.34, 0.20, 0.10),
        "teleh4z_arm_left.obj": box(0.24, 0.045, 0.035),
        "teleh4z_arm_left_simple.obj": box(0.24, 0.045, 0.035),
        "teleh4z_arm_right.obj": box(0.24, 0.045, 0.035),
        "teleh4z_arm_right_simple.obj": box(0.24, 0.045, 0.035),
        "teleh4z_camera.obj": box(0.035, 0.035, 0.025),
        "teleh4z_waterprop_mount.obj": cylinder(0.025, 0.08, 16, axis="x"),
        "teleh4z_waterprop.obj": propeller(),
        "teleh4z_airprop_leftfront.obj": propeller(),
        "teleh4z_airprop_leftback.obj": propeller(),
        "teleh4z_airprop_rightfront.obj": propeller(),
        "teleh4z_airprop_rightback.obj": propeller(),
    }

    for name, triangles in meshes.items():
        path = DATA_DIR / name
        if path.exists():
            print(f"[SKIP] {path}")
            continue
        write_obj(path, triangles)
        print(f"[OK] {path}")

    print()
    print("Generated placeholder meshes for smoke tests only.")
    print("Replace these files with real Teleh4z meshes before using experiment data.")


if __name__ == "__main__":
    main()
