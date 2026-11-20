#!/usr/bin/env python3
"""Convert sibling Gazebo CAD assets to Stonefish OBJ meshes with vertex normals.

Use --simplify to also generate the four *_simple.obj files used by the
velocity/ground/scenario-file demos. No placeholder geometry is used.
"""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import shutil

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
FILES_TO_CONVERT = [
    ('body_main_colored.dae', 'teleh4z_body.obj'),
    ('buoyancy_shell_colored.dae', 'teleh4z_buoyancy_shell.obj'),
    ('arm_left_colored.dae', 'teleh4z_arm_left.obj'),
    ('arm_right_colored.dae', 'teleh4z_arm_right.obj'),
    ('camera.stl', 'teleh4z_camera.obj'),
    ('waterprop_mont.stl', 'teleh4z_waterprop_mount.obj'),
    ('waterprop.stl', 'teleh4z_waterprop.obj'),
    ('airprop_leftfront.stl', 'teleh4z_airprop_leftfront.obj'),
    ('airprop_leftback.stl', 'teleh4z_airprop_leftback.obj'),
    ('airprop_rightfront.stl', 'teleh4z_airprop_rightfront.obj'),
    ('airprop_rightback.stl', 'teleh4z_airprop_rightback.obj'),
]
TEXTURES = ['bodymain.png', 'buoyancy_shell_basecolor.png', 'carbon.jpg']


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_obj_with_normals(mesh, path):
    vertices, faces = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    if not len(vertices) or not len(faces) or not np.isfinite(vertices).all():
        raise ValueError(f'Invalid mesh: {path.name}')
    # Preserve the original converter's equal-weight face-normal accumulation.
    edges_a = vertices[faces[:, 1]] - vertices[faces[:, 0]]
    edges_b = vertices[faces[:, 2]] - vertices[faces[:, 0]]
    face_normals = np.cross(edges_a, edges_b)
    lengths = np.linalg.norm(face_normals, axis=1)
    valid = lengths > 1e-10
    face_normals[valid] /= lengths[valid, None]
    normals = np.zeros_like(vertices)
    for corner in range(3):
        np.add.at(normals, faces[:, corner], face_normals)
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-10
    normals[valid] /= lengths[valid, None]
    with path.open('w', encoding='utf-8') as out:
        out.write('# TeleH4Z real CAD mesh converted for Stonefish\n')
        for vertex in vertices:
            out.write('v {:.6f} {:.6f} {:.6f}\n'.format(*vertex))
        for normal in normals:
            out.write('vn {:.6f} {:.6f} {:.6f}\n'.format(*normal))
        for face in faces + 1:
            out.write('f ' + ' '.join(f'{i}//{i}' for i in face) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path,
                        default=ROOT.parent / 'teleaqua-resources/models/teleh4z/meshes')
    parser.add_argument('--dest-dir', type=Path, default=ROOT / 'Tests/Data')
    parser.add_argument('--simplify', action='store_true')
    parser.add_argument('--target-faces', type=int, default=20000)
    parser.add_argument('--force', action='store_true', help='Replace existing generated meshes')
    args = parser.parse_args()
    if args.target_faces < 4:
        parser.error('--target-faces must be at least 4')
    sources = [args.source_dir / name for name, _ in FILES_TO_CONVERT]
    sources += [args.source_dir / name for name in TEXTURES]
    missing = [str(path) for path in sources if not path.is_file()]
    if missing:
        parser.error('Missing source assets:\n' + '\n'.join(missing))
    outputs = [args.dest_dir / name for _, name in FILES_TO_CONVERT]
    if args.simplify:
        outputs += [args.dest_dir / name.replace('.obj', '_simple.obj')
                    for _, name in FILES_TO_CONVERT[:4]]
    existing = [str(path) for path in outputs if path.exists()]
    if existing and not args.force:
        parser.error('Outputs exist; use --force to regenerate:\n' + '\n'.join(existing))
    args.dest_dir.mkdir(parents=True, exist_ok=True)
    records = []
    for index, (source_name, dest_name) in enumerate(FILES_TO_CONVERT):
        source = args.source_dir / source_name
        mesh = trimesh.load(source, process=True)
        if isinstance(mesh, trimesh.Scene):
            mesh = mesh.to_geometry()  # Apply scene-node transforms before concatenation.
        variants = [(dest_name, mesh)]
        if args.simplify and index < 4:
            simple = mesh.copy()
            if len(simple.faces) > args.target_faces:
                simple = simple.simplify_quadric_decimation(face_count=args.target_faces)
            variants.append((dest_name.replace('.obj', '_simple.obj'), simple))
        for name, geometry in variants:
            dest = args.dest_dir / name
            write_obj_with_normals(geometry, dest)
            records.append(dict(source=source_name, source_sha256=sha256(source), output=name,
                                output_sha256=sha256(dest), vertices=len(geometry.vertices),
                                faces=len(geometry.faces), bounds_m=geometry.bounds.tolist()))
            print(f'[OK] {source_name} -> {name}: {len(geometry.faces)} faces')
    for name in TEXTURES:
        source, dest = args.source_dir / name, args.dest_dir / name
        if source.resolve() != dest.resolve():
            shutil.copy2(source, dest)
    manifest = dict(description='Generated from real Gazebo CAD assets, not placeholders',
                    packages={name: importlib.metadata.version(name)
                              for name in ('numpy', 'trimesh', 'pycollada')},
                    target_faces=args.target_faces if args.simplify else None, meshes=records)
    if args.simplify:
        manifest['packages']['fast-simplification'] = importlib.metadata.version('fast-simplification')
    (args.dest_dir / 'teleh4z_mesh_manifest.json').write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
