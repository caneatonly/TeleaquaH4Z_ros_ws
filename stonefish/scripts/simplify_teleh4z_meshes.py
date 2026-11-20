#!/usr/bin/env python3
"""
Simplified mesh generation for physics simulation.
Creates low-poly versions of meshes for faster physics computation.
"""

import trimesh
import os
import numpy as np

SOURCE_DIR = "/home/clj/teleaqua-resources/models/teleh4z/meshes"
DEST_DIR = "/home/clj/stonefish_base/Tests/Data"

# Target face count for simplified meshes - increased for better quality
TARGET_FACES = 20000  # Increased from 5000 for better visual quality

FILES_TO_SIMPLIFY = [
    ("body_main_colored.dae", "teleh4z_body_simple.obj"),
    ("buoyancy_shell_colored.dae", "teleh4z_buoyancy_shell_simple.obj"),
    ("arm_left_colored.dae", "teleh4z_arm_left_simple.obj"),
    ("arm_right_colored.dae", "teleh4z_arm_right_simple.obj"),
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
        f.write("# Simplified OBJ file for Stonefish physics\n")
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
    """Load mesh and simplify it."""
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
        print(f"  Original: {original_faces} faces")

        # Simplify mesh - use more conservative approach
        if original_faces > target_faces:
            # Calculate reduction ratio (0.0 = no reduction, 1.0 = maximum reduction)
            # We want to keep target_faces, so reduction = 1 - (target / original)
            reduction = 1.0 - (target_faces / original_faces)
            mesh = mesh.simplify_quadric_decimation(reduction)
            print(f"  Simplified: {len(mesh.faces)} faces (reduction ratio: {reduction:.2f})")

            # Fix any mesh issues
            mesh.process()  # This removes duplicate faces and fixes normals
            print(f"  After cleanup: {len(mesh.faces)} faces")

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
    print("Generating Simplified Meshes for Physics")
    print("=" * 60)
    print(f"Target faces: {TARGET_FACES}")
    print()

    os.makedirs(DEST_DIR, exist_ok=True)

    for source_file, dest_file in FILES_TO_SIMPLIFY:
        simplify_mesh(source_file, dest_file, TARGET_FACES)
        print()


if __name__ == "__main__":
    main()