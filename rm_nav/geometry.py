"""Accelerated queries against the actual, compiled MuJoCo arena triangles."""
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
    return RayMeshIntersector(surface)
