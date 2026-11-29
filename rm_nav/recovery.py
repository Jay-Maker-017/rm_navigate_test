"""Blind coarse-to-fine registration of a fresh spinning scan to the CAD prior."""
from collections import deque

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation

from .common import ROBOT, planar, rigid


class SpinScan:
    """Deskew with the centered IMU while translation is held during recovery."""

    def __init__(self):
        self.attitude = np.eye(3)
        self.times = deque(maxlen=600)
        self.frames = deque(maxlen=600)
        self.clouds = deque(maxlen=400)

    def observe(self, ns, acceleration, gyro, dt, points):
        if not self.times:
            up = acceleration/np.linalg.norm(acceleration)
            front = np.array([1., 0., 0.])-up[0]*up
            front /= np.linalg.norm(front)
            self.attitude = np.vstack((front, np.cross(up, front), up))
        else:
            self.attitude = self.attitude @ Rotation.from_rotvec(gyro*dt).as_matrix()
        self.times.append(ns)
        self.frames.append(self.attitude)
        if points is not None and len(points):
            self.clouds.append(points @ self.attitude.T)

    def frame_at(self, ns):
        idx = int(np.searchsorted(self.times, ns))
        if ns < self.times[0] or idx == len(self.times):
            return None
        return rigid(self.frames[idx], np.zeros(3))

    def cloud(self):
        return np.vstack(self.clouds)


def voxel_sample(points, resolution, limit):
    _, idx = np.unique(np.floor(points/resolution).astype(np.int32), axis=0, return_index=True)
    rng = np.random.default_rng(27)
    if len(idx) > limit:
        idx = rng.choice(idx, limit, replace=False)
    return points[idx]


class FieldSearch:
    def __init__(self, terrain, prior):
        self.prior = prior
        self.res = .12
        points = prior.data
        self.origin = points.min(axis=0)-.5
        keys = np.floor((points-self.origin)/self.res).astype(np.int32)
        occupancy = np.zeros(keys.max(axis=0)+6, dtype=bool)
        occupancy[tuple(keys.T)] = True
        self.grid = (distance_transform_edt(~occupancy)*self.res).clip(0., .46).astype(np.float32)
        rows, cols = np.where(terrain.free & (terrain.clear >= ROBOT["planning_radius"]))
        step = max(1, round(.32/terrain.res))
        keep = ((rows % step == 0) & (cols % step == 0)
                & np.isfinite(terrain.z[rows, cols]))
        self.centers = np.column_stack((terrain.origin + terrain.res*(np.column_stack(
            (cols[keep], rows[keep])) + .5), terrain.z[rows[keep], cols[keep]]+ROBOT["base_z_above_ground"]))

    def loss(self, query):
        i = np.floor((query-self.origin)/self.res).astype(np.int32)
        valid = ((i >= 0) & (i < self.grid.shape)).all(axis=-1)
        values = np.full(valid.shape, .46, dtype=np.float32)
        values[valid] = self.grid[tuple(i[valid].T)]
        return values.mean(axis=-1)

    def solve(self, cloud, start_xy=None):
        """Inputs and score use sensor data and the prior, never the teleport pose."""
        distance = np.linalg.norm(cloud, axis=1)
        cloud = cloud[(distance > .42) & (distance < 18.)]
        features = cloud[cloud[:, 2] > .15]
        coarse = np.vstack((voxel_sample(cloud, .18, 95), voxel_sample(features, .18, 65)))
        fine = np.vstack((voxel_sample(cloud, .10, 490), voxel_sample(features, .10, 200)))
        if len(coarse) < 55:
            return None
        centers = self.centers
        if start_xy is not None:
            centers = centers[np.linalg.norm(centers[:, :2]-start_xy, axis=1) < 1.]
        if not len(centers):
            return None
        hypotheses = []
        for yaw in np.arange(72)*np.pi/36:
            oriented = coarse @ planar(yaw).T
            scores = self.loss(oriented[None, :, :] + centers[:, None, :])
            best = np.argsort(scores)[:10]
            hypotheses.extend((scores[i], yaw, centers[i]) for i in best)
        candidates = []
        for score, yaw, xyz in sorted(hypotheses, key=lambda h: h[0]):
            if any(np.linalg.norm(xyz-c[2]) < .62 and np.cos(yaw-c[1]) > .96 for c in candidates):
                continue
            candidates.append((score, yaw, xyz))
            if len(candidates) == 22:
                break
        def refine(yaw, xyz, iterations):
            r, xyz = planar(yaw), xyz.copy()
            for _ in range(iterations):
                at = fine @ r.T + xyz
                d, idx = self.prior.query(at)
                w = 1. / (1.+(d/.14)**2)
                w /= w.sum()
                target = self.prior.data[idx]
                a, b = w @ at, w @ target
                axy, bxy = (at-a)[:, :2], (target-b)[:, :2]
                dot = np.sum(w*np.sum(axy*bxy, axis=1))
                cross = np.sum(w*(axy[:, 0]*bxy[:, 1]-axy[:, 1]*bxy[:, 0]))
                r = planar(np.clip(np.arctan2(cross, dot), -.075, .075)) @ r
                xyz += np.clip(b-a, -.14, .14)
            d, _ = self.prior.query(fine @ r.T + xyz)
            return float(np.minimum(d, .35).mean()), xyz, r

        refined = [refine(yaw, xyz, 25) for _, yaw, xyz in candidates]
        initial = min(refined, key=lambda c: c[0])
        _, xyz, r = initial
        angle = float(np.arctan2(r[1, 0], r[0, 0]))
        # Test the field's mirrored half explicitly. A coarse grid can miss
        # this alternative in the wave lanes even though the geometry matches.
        if start_xy is None:
            refined.append(refine(angle+np.pi, xyz*[-1., -1., 1.], 20))
        refined.append(refine(angle, xyz, 24))
        refined.sort(key=lambda c: c[0])
        best, xyz, r = refined[0]
        alternatives = [loss for loss, other, rot in refined[1:]
                        if np.linalg.norm(xyz-other) > .75 or np.trace(r.T @ rot) < 2.85]
        # Require both agreement with the CAD and separation from a different place/heading.
        if best > .072 or (alternatives and min(alternatives)-best < .010):
            return None
        return rigid(r, xyz), best
