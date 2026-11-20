#!/usr/bin/env python3
"""
Generate physics-optimized meshes for Stonefish.
Creates low-poly versions specifically for fluid dynamics computation.
Target: 2000-5000 faces (sufficient for accurate hydrodynamic parameters)
"""

import trimesh
import os
import numpy as np

SOURCE_DIR = "/home/clj/stonefish_base/Tests/Data"
DEST_DIR = "/home/clj/stonefish_base/Tests/Data"

# Target face count for physics meshes
# Research shows 2000-5000 faces are sufficient for accurate MVAE computation
TARGET_FACES = 3000

FILES_TO_SIMPLIFY = [
    ("teleh4z_body.obj", "teleh4z_body_physics.obj"),
    ("teleh4z_buoyancy_shell.obj", "teleh4z_buoyancy_shell_physics.obj"),
    ("teleh4z_arm_left.obj", "teleh4z_arm_left_physics.obj"),
    ("teleh4z_arm_right.obj", "teleh4z_arm_right_physics.obj"),
]


def compute_vertex_normals(vertices, faces):
    """Compute vertex normals from faces."""
    normals = np.zeros_like(vertices)
    for face in faces:
        v0, v1, v2 = vertices[face[0]], vertices[face[1]], vertices[face[2]]
        edge1 = v1 - v0
        edge2 = v2 - v0
        face_normal = np.cross(edge1, edge2)
        face_normal_len = np.linalg.norm(face_normal)
        if face_normal_len > 1e-10:
            face_normal = face_normal / face_normal_len
        for vi in face:
            normals[vi] += face_normal
    for i in range(len(normals)):
        n_len = np.linalg.norm(normals[i])
        if n_len > 1e-10:
            normals[i] = normals[i] / n_len
    return normals


def write_obj_with_normals(vertices, faces, normals, filepath):
    """Write mesh to OBJ file with vertex normals."""
    with open(filepath, 'w') as f:
        f.write("# Physics-optimized OBJ file for Stonefish\n")
        f.write(f"# Vertices: {len(vertices)}, Faces: {len(faces)}\n\n")
        for v in vertices:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        f.write("\n")
        for n in normals:
            f.write(f"vn {n[0]:.6f} {n[1]:.6f} {n[2]:.6f}\n")
        f.write("\n")
        for face in faces:
            f.write(f"f {face[0]+1}//{face[0]+1} {face[1]+1}//{face[1]+1} {face[2]+1}//{face[2]+1}\n")
    return True


def simplify_mesh(source_file, dest_file, target_faces):
    """Load mesh and simplify it for physics computation."""
    source_path = os.path.join(SOURCE_DIR, source_file)
    dest_path = os.path.join(DEST_DIR, dest_file)

    if not os.path.exists(source_path):
        print(f"  [SKIP] Source not found: {source_file}")
        return False

    try:
        mesh = trimesh.load(source_path)
        if isinstance(mesh, trimesh.Scene):
            mesh = trimesh.util.concatenate(mesh.geometry.values())

        original_faces = len(mesh.faces)
        original_vertices = len(mesh.vertices)
        print(f"  Original: {original_vertices} vertices, {original_faces} faces")

        # Simplify mesh
        if original_faces > target_faces:
            reduction = 1.0 - (target_faces / original_faces)
            mesh = mesh.simplify_quadric_decimation(reduction)
            print(f"  Simplified: {len(mesh.vertices)} vertices, {len(mesh.faces)} faces")

        vertices = mesh.vertices
        faces = mesh.faces
        normals = compute_vertex_normals(vertices, faces)

        write_obj_with_normals(vertices, faces, normals, dest_path)
        print(f"  [OK] {source_file} -> {dest_file}")
        return True

    except Exception as e:
        print(f"  [ERROR] {source_file}: {e}")
        return False


def main():
    print("=" * 60)
    print("Generating Physics-Optimized Meshes")
    print("=" * 60)
    print(f"Target faces: {TARGET_FACES}")
    print(f"Source: {SOURCE_DIR}")
    print(f"Destination: {DEST_DIR}")
    print()

    os.makedirs(DEST_DIR, exist_ok=True)

    success_count = 0
    for source_file, dest_file in FILES_TO_SIMPLIFY:
        if simplify_mesh(source_file, dest_file, TARGET_FACES):
            success_count += 1
        print()

    print(f"Completed: {success_count}/{len(FILES_TO_SIMPLIFY)} files processed")


if __name__ == "__main__":
    main()
