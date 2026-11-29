"""Bake the RM27 mesh, conservative terrain grid and XYZ prior point cloud."""
import argparse
from pathlib import Path

import mujoco
import numpy as np
import trimesh

from .common import ASSETS, LIDAR, LIDAR_POS, ROBOT
from .geometry import arena_caster

XML = """<mujoco model="RMUC2027 navigation">
  <compiler angle="degree"/>
  <option timestep=".005"/>
  <asset><mesh name="rm27" file="arena.obj" inertia="shell" maxhullvert="32"/></asset>
  <worldbody>
    <light pos="0 0 8" dir="0 0 -1" directional="true"/>
    <geom name="arena" type="mesh" mesh="rm27" group="0" contype="0" conaffinity="0" rgba=".65 .70 .77 1"/>
    <body name="guibu" mocap="true" pos="0 0 0.5">
      <geom type="box" pos="0 0 .024" size=".225 .225 .04" group="2" rgba=".11 .35 .70 1"/>
      <geom type="box" pos=".13 0 .07" size=".09 .08 .012" group="2" rgba=".28 .72 .94 1"/>
      <geom type="cylinder" size=".031 .026" pos="{xyz}" xyaxes="{axes}" group="2" rgba=".05 .75 .60 1"/>
      <site name="{lidar}" pos="{xyz}" xyaxes="{axes}" size=".012" />
      <site name="imu" pos="{xyz}" size=".008" />
    </body>
  </worldbody>
</mujoco>
"""


def pcd_write(path, points):
    header = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
              f"COUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
              f"POINTS {len(points)}\nDATA binary\n")
    with path.open("wb") as out:
        out.write(header.encode())
        out.write(np.ascontiguousarray(points, dtype="<f4").tobytes())


def bake(glb):
    s = trimesh.load_scene(glb, process=False)
    mesh = s.to_mesh()
    # GLTF Y up -> MuJoCo/ROS Z up: (x, y, z) becomes (x, -z, y).
    mesh.vertices = mesh.vertices[:, [0, 2, 1]] * [1.0, -1.0, 1.0]
    mesh.update_faces(mesh.area_faces > 1.0e-8)
    mesh.merge_vertices(merge_tex=True, merge_norm=True, digits_vertex=6)
    mesh.update_faces(mesh.nondegenerate_faces(height=1.0e-6) & mesh.unique_faces())
    mesh.remove_unreferenced_vertices()
    print(f"RM27 bounds (m): {mesh.bounds.tolist()}; triangles: {len(mesh.faces)}", flush=True)
    if not np.allclose(mesh.extents[:2], [28, 16], rtol=.04):
        raise ValueError("Unexpected field extent; expected 28 × 16 m in map x/y")
    # Drop imported CAD materials. MJCF uses a single display material.
    mesh.visual = trimesh.visual.ColorVisuals(mesh)
    (ASSETS / "arena.obj").write_text(trimesh.exchange.obj.export_obj(
        mesh, include_normals=False, include_color=False, include_texture=False))
    fmt = lambda values: " ".join(map(str, values))
    xml_path = ASSETS / "arena.xml"
    xml_path.write_text(XML.format(xyz=fmt(LIDAR_POS), axes=fmt(LIDAR["xyaxes"]), lidar=LIDAR["frame"]))
    m = mujoco.MjModel.from_xml_path(str(xml_path))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    res = ROBOT["grid_resolution"]
    origin = np.floor(mesh.bounds[0, :2] / res) * res
    nx, ny = np.ceil((mesh.bounds[1, :2] - origin) / res).astype(int)
    x, y = np.meshgrid(np.arange(nx), np.arange(ny))
    xy = origin + res*(np.column_stack((x.ravel(), y.ravel())) + .5)
    top = mesh.bounds[1, 2] + 1.
    start = np.column_stack((xy, np.full(len(xy), top)))
    direction = np.repeat([[0., 0., -1.]], len(xy), axis=0)
    caster = arena_caster(m, d)
    loc, ray, tri = caster.intersects_location(start, direction, multiple_hits=True)
    heights = loc[:, 2]
    normal = caster.mesh.face_normals[tri, 2]
    order = np.lexsort((heights, ray))
    rays, h, normal = ray[order], heights[order], normal[order]
    z = np.full(len(xy), np.nan)
    for i, j in zip(np.r_[0, np.flatnonzero(np.diff(rays)) + 1],
                    np.r_[np.flatnonzero(np.diff(rays)) + 1, len(rays)]):
        for k in range(i, j):
            if normal[k] <= .08:
                continue
            above = h[k+1:j][h[k+1:j] > h[k] + .012]
            if not len(above) or above[0] - h[k] >= ROBOT["headroom_m"]:
                z[rays[i]] = h[k]
                break
    z = z.reshape(ny, nx)
    np.savez_compressed(ASSETS / "terrain.npz", z=z, origin=origin, resolution=res)
    pts, _ = trimesh.sample.sample_surface(mesh, 950_000, seed=27)
    _, indices = np.unique(np.floor(pts/.045).astype(np.int32), axis=0, return_index=True)
    pcd_write(ASSETS / "prior.pcd", pts[indices])
    print(f"Grid {nx} x {ny}; prior cloud {len(indices)} points", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--glb", type=Path, default=ASSETS / "GROUND_RM27.glb")
    bake(parser.parse_args().glb)
