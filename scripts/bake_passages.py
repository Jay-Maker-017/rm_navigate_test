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


def bake_passages():
    model = mujoco.MjModel.from_xml_path(str(ASSETS / "arena.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    caster = arena_caster(model, data)
    arrays = {}
    for p in PASSAGES:
        dist = np.linspace(p.staging[0]-.16, p.staging[1]+.16, 401)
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
    np.savez_compressed(PROFILE, **arrays)


if __name__ == "__main__":
    bake_passages()
