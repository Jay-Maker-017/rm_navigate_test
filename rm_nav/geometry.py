"""Accelerated queries against the actual, compiled MuJoCo arena triangles."""
from collections import defaultdict

import mujoco
import numpy as np
import trimesh
from trimesh.ray.ray_pyembree import RayMeshIntersector


def arena_caster(model, data):
    geom = model.geom("arena").id
    mesh = model.geom_dataid[geom]
    v, nv = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    f, nf = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
    rot = data.geom_xmat[geom].reshape(3, 3)
    vertices = model.mesh_vert[v:v+nv] @ rot.T + data.geom_xpos[geom]
    surface = trimesh.Trimesh(vertices=vertices, faces=model.mesh_face[f:f+nf], process=False)
    combined = [surface]
    for i in range(model.ngeom):
        if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "").startswith("recovery_marker_"):
            transform = np.eye(4)
            transform[:3, :3] = data.geom_xmat[i].reshape(3, 3)
            transform[:3, 3] = data.geom_xpos[i]
            combined.append(trimesh.creation.box(extents=2*model.geom_size[i], transform=transform))
    return RayMeshIntersector(trimesh.util.concatenate(combined) if len(combined) > 1 else surface)


class RobotOcclusion:
    """Static triangle BVHs in the rotating platform, arm and head frames."""
    def __init__(self, model, data):
        # These solid CAD caps enclose their own optical origin. The real
        # window transmits within the sensor FoV; keep each cap opaque to the
        # opposite sensor and retain both mounting brackets.
        aperture = {model.site("mid360_left").id: "cad_part_026_34",
                    model.site("mid360_right").id: "cad_part_028_36"}
        groups = defaultdict(list)
        links = {model.body(name).id for name in ("large_yaw", "roll_carrier", "small_yaw")}
        for geom in range(model.ngeom):
            if model.geom_group[geom] != 2 or model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            body = int(model.geom_bodyid[geom])
            while body and body not in links:
                body = int(model.body_parentid[body])
            if not body:  # Kinematic chassis collision continues to use the square footprint.
                continue
            mesh = model.geom_dataid[geom]
            v, nv = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            f, nf = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
            vertices = model.mesh_vert[v:v+nv] @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
            vertices = (vertices-data.xpos[body]) @ data.xmat[body].reshape(3, 3)
            surface = trimesh.Trimesh(vertices=vertices, faces=model.mesh_face[f:f+nf], process=False)
            groups[body].append((model.geom(geom).name, surface))
        cache = {}
        self.links = {}
        for site, cap in aperture.items():
            self.links[site] = []
            for body, parts in groups.items():
                subset = tuple(name for name, _ in parts if name != cap)
                key = body, subset
                if key not in cache:
                    tree = RayMeshIntersector(trimesh.util.concatenate([mesh for name, mesh in parts if name != cap]))
                    tree.intersects_any([[2, 2, 2]], [[0, 0, 1]])
                    cache[key] = tree
                self.links[site].append((body, cache[key]))

    def ranges(self, data, site, origin, directions):
        nearest = np.full(len(directions), np.inf)
        for body, caster in self.links[site]:
            rot = data.xmat[body].reshape(3, 3)
            dirs = directions @ rot
            p = (origin-data.xpos[body]) @ rot
            # Optical origin is on the housing. Tiny CAD seams at the origin
            # are not objects in the beam; farther hits inside the blind zone are.
            origins = p + .003*dirs
            hit, idx, _ = caster.intersects_location(origins, dirs, multiple_hits=False)
            nearest[idx] = np.minimum(nearest[idx], np.linalg.norm(hit-p, axis=1))
        return nearest
