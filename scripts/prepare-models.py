"""Generate the lightweight studio meshes from the three Rhino STLs (millimetres).

Usage: python scripts/prepare-models.py "/path/to/STL FILES"
Requires numpy scipy trimesh fast-simplification embreex
"""
import json
import sys
from pathlib import Path

import numpy as np
import trimesh
from trimesh.ray.ray_pyembree import RayMeshIntersector


def refine(mesh, spacing):
    # Split long edges shared by planar faces so they have enough samples for
    # baked shadows. Reuse each midpoint on BOTH sides to preserve alignment.
    vertices = mesh.vertices.tolist()
    faces = mesh.faces.tolist()
    for _ in range(20):
        edges = {}
        next_faces = []
        p = np.array(vertices)[faces]
        lengths = ((p - np.roll(p, -1, axis=1))**2).sum(axis=2)
        for i in np.flatnonzero(lengths.max(axis=1) > spacing**2):
            f = faces[i]
            j = lengths[i].argmax()
            a, b = sorted((f[j], f[(j+1) % 3]))
            if (a,b) not in edges:
                edges[a,b] = len(vertices)
                vertices.append([(x+y)/2 for x,y in zip(vertices[a],vertices[b])])
        if not edges:
            break
        for f in faces:
            pending = [f]
            while pending:
                a,b,c = pending.pop()
                for _ in range(3):
                    mid = edges.get((min(a,b), max(a,b)))
                    if mid is not None:
                        pending.extend(((a,mid,c), (mid,b,c)))
                        break
                    a,b,c = b,c,a
                else:
                    next_faces.append((a,b,c))
        faces = next_faces
    return trimesh.Trimesh(vertices, faces, process=False)


def bake_ambient(mesh):
    rays = RayMeshIntersector(mesh)
    n = mesh.vertex_normals
    origin = mesh.vertices + n * 0.035
    samples = np.arange(384)
    angle = samples * np.pi * (3 - np.sqrt(5))
    height = (samples + 0.5) * 2 / len(samples) - 1
    radius = np.sqrt(1 - height**2)
    visibility = np.zeros(len(n))
    for direction in np.stack([radius*np.cos(angle), radius*np.sin(angle), height], axis=1):
        cosine = n @ direction
        idx = np.flatnonzero(cosine > 0)
        if len(idx):
            hits = rays.intersects_first(origin[idx], np.tile(direction, (len(idx),1)))
            visibility[idx] += (hits == -1) * cosine[idx]
    return np.clip(visibility * 4 / len(samples), 0.06, 1)


def prepare(filename, label, pivot, moving, budget, tilt=0):
    mesh = trimesh.load_mesh(Path(sys.argv[1]) / filename)
    volume = mesh.volume
    # Rhino X is the shaft axis. Turn the arm and rotor from hanging to upright.
    x,y,z = (mesh.vertices - pivot).T
    mesh.vertices = np.column_stack((y, -z, -x) if moving else (-y, z, -x))
    if tilt:
        mesh.apply_transform(trimesh.transformations.rotation_matrix(tilt, [0, 0, 1]))
    mesh = mesh.simplify_quadric_decimation(face_count=budget)
    assert mesh.is_watertight and abs(mesh.volume / volume - 1) < .001
    mesh = refine(mesh, 6)
    mesh = trimesh.graph.smooth_shade(mesh, angle=np.radians(26), facet_minarea=None)
    shade = bake_ambient(mesh)
    colors = np.full((len(shade), 4), 255, dtype=np.uint8)
    colors[:,:3] = np.round((shade[:,None]**1.28) * 255)
    mesh.visual.vertex_colors = colors
    out = Path(__file__).resolve().parents[1] / 'public' / 'models' / (label + '.glb')
    out.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(out, include_normals=True)
    print(filename, mesh, 'relative volume change', mesh.volume / volume - 1)


report = Path(__file__).resolve().parents[1] / 'measurements' / 'printed-parts.json'
parts = json.loads(report.read_text())['parts']
arm, rotor, mount = parts['arm'], parts['rotor'], parts['mount']
y, z = np.subtract(arm['motor_yz_mm'], arm['pivot_yz_mm'])
# Align the two fitted bore centers with the local vertical.
prepare(rotor['file'], 'rotor', (-77.06541, *rotor['axis_yz_mm']), True, 7600)
prepare(arm['file'], 'arm', (0, *arm['pivot_yz_mm']), True, 4400, np.arctan2(y, -z))
prepare(mount['file'], 'mount', (0, *mount['axis_yz_mm']), False, 8200)
