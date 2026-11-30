"""Keyboard-controlled kinematic scene actors, independent of obstacle detection."""
from dataclasses import dataclass
import json
import math

import mujoco
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
from trimesh.ray.ray_pyembree import RayMeshIntersector

from .common import ASSETS, ROBOT
from .gimbal import wrap

DIRECTORY = ASSETS / "obstacle_robots"
SPECS = json.loads((DIRECTORY / "robots.json").read_text())
NAMES = tuple(spec["name"] for spec in SPECS)
DEFAULT_SPAWNS = tuple(tuple(spec["spawn"]) for spec in SPECS)


def add_models(scene):
    for cfg in SPECS:
        body = scene.worldbody.add_body(name=cfg["name"], mocap=True, pos=[0, 0, -10])
        for i, part in enumerate(cfg["meshes"]):
            name = f'{cfg["name"]}_{i}'
            scene.add_mesh(name=name, file=f'obstacle_robots/{part["file"]}', maxhullvert=16,
                           inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
            body.add_geom(name=name, meshname=name, type=mujoco.mjtGeom.mjGEOM_MESH,
                          rgba=[*part["rgb"], 1.], contype=0, conaffinity=0, group=1)


@dataclass
class Actor:
    body: int
    mocap: int
    xy: np.ndarray
    radius: float
    height: float
    caster: RayMeshIntersector
    yaw: float = 0.
    target: tuple = (0., 0., 0.)
    updated: float = -math.inf

    def ranges(self, data, origin, directions):
        p = data.mocap_pos[self.mocap]
        delta = p-origin
        # Suppress expensive ray queries for beams that cannot reach this actor.
        along = directions @ delta
        hits = (along > -1.) & (along < 19.) & (delta @ delta-along**2 < 1.**2)
        idx = np.flatnonzero(hits)
        if not len(idx):
            return idx, np.empty(0)
        rot = data.xmat[self.body].reshape(3, 3)
        at = (origin-p) @ rot
        xyz, ray, _ = self.caster.intersects_location(
            np.broadcast_to(at, (len(idx), 3)), directions[idx] @ rot, multiple_hits=False)
        return idx[ray], np.linalg.norm(xyz-at, axis=1)


class ObstacleRobots:
    def __init__(self, model, data, terrain, spawns, ego):
        self.terrain = terrain
        self.data = data
        self.actors = {}
        self.ego_radius = ROBOT["footprint_radius"]
        for cfg, xy in zip(SPECS, spawns):
            if xy is None:
                continue
            xy = np.array(xy, dtype=float)
            parts = [trimesh.load(DIRECTORY / part["file"], force="mesh", process=False) for part in cfg["meshes"]]
            caster = RayMeshIntersector(trimesh.util.concatenate(parts))
            caster.intersects_any([[2, 2, 2]], [[0, 0, 1]])
            body = model.body(cfg["name"])
            actor = Actor(body.id, int(body.mocapid[0]), xy, cfg["radius"], cfg["height"], caster)
            if not self.allowed(actor, xy, ego):
                raise ValueError(f'{cfg["name"]} spawn {xy.tolist()} needs clear floor and separation from the other robots')
            self.actors[cfg["name"]] = actor
            self.move(actor)

    def allowed(self, actor, xy, ego):
        c, r = self.terrain.cell(xy)
        if not self.terrain.inside(c, r) or self.terrain.clear[r, c] < actor.radius:
            return False
        for gate in self.terrain.passages:
            along, lateral = gate.coordinates(xy)
            if (abs(along) <= gate.roof_half_depth+actor.radius and abs(lateral) < gate.width*.5
                    and actor.height > gate.floor_ceiling):
                return False
        return (np.linalg.norm(xy-ego) >= actor.radius+self.ego_radius
                and all(a is actor or np.linalg.norm(a.xy-xy) >= actor.radius+a.radius
                        for a in self.actors.values()))

    def move(self, actor):
        z, gx, gy = self.terrain.ground(actor.xy)
        up = np.array([-gx, -gy, 1.])
        up /= np.linalg.norm(up)
        x, y = math.cos(actor.yaw), math.sin(actor.yaw)
        front = np.array([x, y, gx*x+gy*y])
        front /= np.linalg.norm(front)
        self.data.mocap_pos[actor.mocap] = [*actor.xy, z]
        q = Rotation.from_matrix(np.column_stack((front, np.cross(up, front), up))).as_quat()
        self.data.mocap_quat[actor.mocap] = q[[3, 0, 1, 2]]

    def set_command(self, name, x, y, yaw, now):
        if name in self.actors and np.isfinite([x, y, yaw]).all():
            actor = self.actors[name]
            v = np.array([x, y])
            actor.target = (*v/max(1., np.linalg.norm(v)/1.1), float(np.clip(yaw, -2., 2.)))
            actor.updated = now

    def advance(self, ego, now, dt):
        for actor in self.actors.values():
            if now-actor.updated > .35 or not any(actor.target):
                continue
            x, y, turning = actor.target
            nxt = actor.xy+dt*np.array([x, y])
            if (x or y) and self.allowed(actor, nxt, ego):
                actor.xy = nxt
            actor.yaw = wrap(actor.yaw+turning*dt)
            self.move(actor)

    def ego_clear(self, xy):
        return all(np.linalg.norm(xy-a.xy) >= self.ego_radius+a.radius for a in self.actors.values())

    def nearest_returns(self, origin, dirs, ranges):
        for actor in self.actors.values():
            if np.linalg.norm(actor.xy-origin[:2]) > 19.:
                continue
            idx, dist = actor.ranges(self.data, origin, dirs)
            ranges[idx] = np.minimum(ranges[idx], dist)
