#!/usr/bin/env python3
"""Bake the two stock Daedalus GLBs into ground-aligned, colored MuJoCo mesh parts."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
# Daedalus is Y-up, with -Z forward. MuJoCo is Z-up, with +X forward.
AXES = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
ROBOTS = (("hero1", "HERO.glb", (-9.1, -0.7), (.83, .33, .17)),
          ("infantry3", "vehicle.glb", (-9.9, -2.3), (.20, .62, .91)))


def bake(src, out):
    specs = []
    for name, file, spawn, team in ROBOTS:
        scene = trimesh.load_scene(src / file)
        parts = {}
        for node in scene.graph.nodes_geometry:
            transform, geometry = scene.graph[node]
            mesh = scene.geometry[geometry].copy().apply_transform(transform)
            material = getattr(mesh.visual, "material", None)
            key = (getattr(material, "name", None) or "").split(".")[0].upper()
            # Both team-color options occupy the same light-bar slots in the original.
            if key in ("RED", "BLUE"):
                if key == "BLUE":
                    continue
                key = "team"
            elif key in ("WHITE", "DARK", "MAT_1"):
                key = key.lower()
            else:
                key = "detail"
            mesh.vertices = mesh.vertices @ AXES.T
            parts.setdefault(key, []).append(mesh)
        all_vertices = np.vstack([mesh.vertices for group in parts.values() for mesh in group])
        bottom = all_vertices[:, 2].min()
        base = all_vertices[all_vertices[:, 2] < bottom+.25, :2]
        center = (base.min(axis=0)+base.max(axis=0))*.5
        colors = {"team": team, "white": (.69, .72, .75), "dark": (.10, .12, .14),
                  "mat_1": (.32, .35, .39), "detail": (.48, .51, .56)}
        meshes = []
        for key, group in sorted(parts.items()):
            mesh = trimesh.util.concatenate(group)
            mesh.vertices -= [*center, bottom]
            mesh.update_faces(mesh.nondegenerate_faces())
            mesh.merge_vertices(merge_tex=True, merge_norm=True)
            if len(mesh.faces) > 14000:
                mesh = mesh.simplify_quadric_decimation(face_count=14000)
            filename = f"{name}_{key}.stl"
            (out / filename).write_bytes(mesh.export(file_type="stl"))
            meshes.append({"file": filename, "rgb": colors[key]})
        specs.append({"name": name, "spawn": spawn,
                      "radius": round(float(np.linalg.norm(base-center, axis=1).max()), 3),
                      "height": round(float(all_vertices[:, 2].max()-bottom), 3), "meshes": meshes})
    (out / "robots.json").write_text(json.dumps(specs, indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("assets", type=Path, help="Daedalus assets directory containing stock HERO.glb and vehicle.glb")
    args = parser.parse_args()
    output = ROOT / "assets/obstacle_robots"
    output.mkdir(exist_ok=True)
    bake(args.assets, output)
