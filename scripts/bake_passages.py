#!/usr/bin/env python3
"""Sample the driven floor under the six known tunnel roofs from the RM27 mesh."""
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rm_nav.common import ASSETS
from rm_nav.geometry import arena_caster
from rm_nav.passages import PASSAGES, PROFILE


def side_walls(caster, passage, dist, center_floor):
    along = np.linspace(-passage.roof_half_depth-.04, passage.roof_half_depth+.04, 111)
    heights = [.035, .09, .15, .215]
    u, h = np.meshgrid(along, heights)
    floor = np.interp(u, dist, center_floor)
    origins = np.column_stack((passage.point(u.ravel()), (floor+h).ravel()))
    edges = []
    for sign in (-1, 1):
        direction = np.r_[sign*passage.side, 0.]
        hit, ray, tri = caster.intersects_location(origins, np.broadcast_to(direction, origins.shape),
                                                   multiple_hits=False)
        _, v = passage.coordinates(hit[:, :2])
        faces = np.abs(caster.mesh.face_normals[tri] @ direction) > .97
        valid = faces & (sign*v > .25) & (sign*v < .65)
        if valid.sum() < len(origins)//2:
            raise ValueError(f"Missing side wall faces in {passage.name}")
        edges.append((u.ravel()[ray[valid]], v[valid]))
    left, right = edges[0][1].max(), edges[1][1].min()
    if abs((left+right)*.5) > .01 or abs(right-left-passage.width) > .025:
        raise ValueError(f"Lane in {passage.name} disagrees with the sampled wall faces: {left:.3f}, {right:.3f}")
    padding = along[1]-along[0]
    return [min(u.min() for u, _ in edges)-padding, max(u.max() for u, _ in edges)+padding, left, right]


def bake_passages():
    model = mujoco.MjModel.from_xml_path(str(ASSETS / "arena.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    caster = arena_caster(model, data)
    arrays = {}
    for p in PASSAGES:
        dist = np.linspace(p.lane[0]-.16, p.lane[1]+.16, 401)
        side = np.linspace(-.34, .34, 35)
        s, d = np.meshgrid(side, dist)
        xy = p.point(d.ravel(), s.ravel())
        origin = np.column_stack((xy, np.full(len(xy), 4.)))
        hit, ray, tri = caster.intersects_location(origin, np.broadcast_to([0.,0.,-1.], origin.shape),
                                                    multiple_hits=True)
        z = hit[:, 2]
        normal = caster.mesh.face_normals[tri, 2]
        floor = np.full(len(xy), -np.inf)
        valid = (z <= p.floor_ceiling) & (normal > .5)
        np.maximum.at(floor, ray[valid], z[valid])
        if not np.isfinite(floor).all():
            raise ValueError(f"Missing supporting floor in {p.name}")
        roof = np.full(len(xy), np.inf)
        valid = (z > floor[ray]+.20) & (normal < -.40)
        np.minimum.at(roof, ray[valid], z[valid])
        opening = (roof-floor).reshape(d.shape)
        region = np.abs(d) < .14
        measured = float(np.min(opening[region & (np.abs(s)<.24)]))
        if not .24 < measured < .38:
            raise ValueError(f"Unexpected roof in {p.name}: {measured:.3f} m")
        # For the fitted pose, smooth the tessellated driving surface over the wheelbase
        # along the travel axis; blend starts outside the roof.
        base = gaussian_filter(floor.reshape(d.shape), [.065/(dist[1]-dist[0]), 1.])
        arrays[p.name] = base
        arrays[p.name+"_along"] = dist
        arrays[p.name+"_side"] = side
        arrays[p.name+"_headroom"] = measured
        print(f"{p.name}: min measured clearance {measured:.3f} m")
        if p.measure_walls:
            bounds = side_walls(caster, p, dist, floor.reshape(d.shape)[:, len(side)//2])
            arrays[p.name+"_walls"] = bounds
            print(f"{p.name}: side walls {bounds[2]:+.3f}, {bounds[3]:+.3f} m from centreline")
    np.savez_compressed(PROFILE, **arrays)


if __name__ == "__main__":
    bake_passages()
