"""Right-LiDAR prior subtraction, short-lived tracking and swept collision checks."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.ndimage import map_coordinates
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from .common import ROBOT

PRIOR_DISTANCE = .155
CLUSTER_LINK = .21
TRACK_TTL = 1.15
# Clearance above the nominal footprint allows for a partially seen target,
# one acquisition interval of latency and finite braking acceleration.
ROBOT_MARGIN = ROBOT["footprint_radius"] + .13


@dataclass
class Track:
    xy: np.ndarray
    radius: float
    velocity: np.ndarray
    seen: float
    hits: int = 1

    def predict(self, seconds):
        # New or missed targets remain obstacles; only repeat observations
        # estimate motion. Long extrapolations decay towards a stop.
        seconds = np.asarray(seconds)
        delta = .9 * (-np.expm1(-seconds/.9))
        return self.xy + delta[..., None]*self.velocity


class Obstacles:
    def __init__(self, terrain, prior):
        self.terrain = terrain
        self.prior = prior
        self.tracks = []
        self.now = 0.
        self.points = np.empty((0, 3))
        self.grid_xy = terrain.origin + terrain.res * (
            np.stack(np.meshgrid(np.arange(terrain.nx), np.arange(terrain.ny)), axis=-1) + .5)

    def reset(self):
        self.tracks.clear()
        self.points = np.empty((0, 3))

    def detect(self, xyz, base_xy, prior_slack=0.):
        t = self.terrain
        if not len(xyz):
            return []
        cell = t.cell(xyz[:, :2])
        c, r = cell.T
        inside = ((c >= 0) & (c < t.nx) & (r >= 0) & (r < t.ny)
                  & (np.linalg.norm(xyz[:, :2]-base_xy, axis=1) < 6.))
        xyz, c, r = xyz[inside], c[inside], r[inside]
        heights = t.z[r, c].copy()
        for gate in t.passages:
            # Use the lower floor in a passage, not the top of its roof.
            lane = gate.band(xyz[:, :2], extra=.12)
            d, s, z, *_ = t.profiles[gate.name]
            a, b = gate.coordinates(xyz[lane, :2])
            heights[lane] = map_coordinates(z, [(a-d[0])/(d[1]-d[0]), (b-s[0])/(s[1]-s[0])],
                                            order=1, mode="nearest")
        rise = xyz[:, 2]-heights
        xyz = xyz[(rise > .095) & (rise < .65)]
        distance, _ = self.prior.query(xyz, distance_upper_bound=PRIOR_DISTANCE+prior_slack)
        xyz = xyz[~np.isfinite(distance)]
        self.points = xyz
        if len(xyz) < 3:
            return []
        # Work in occupied XY voxels so return-rich surfaces don't dominate a moving centroid.
        voxels, index, counts = np.unique(np.floor(xyz[:, :2]/.085).astype(int), axis=0,
                                          return_inverse=True, return_counts=True)
        samples = np.zeros((len(voxels), 2))
        np.add.at(samples, index, xyz[:, :2])
        samples /= counts[:, None]
        a, b = cKDTree(samples).query_pairs(CLUSTER_LINK, output_type="ndarray").T
        graph = coo_matrix((np.ones(len(a)), (a, b)), shape=(len(samples),)*2)
        n, labels = connected_components(graph, directed=False)
        detections = []
        for i in range(n):
            cluster = samples[labels == i]
            if len(cluster) < 2 or counts[labels == i].sum() < 3:
                continue
            center = (cluster.min(axis=0)+cluster.max(axis=0))*.5
            radius = float(np.linalg.norm(cluster-center, axis=1).max())
            # Keep the radius of a partially observed robot and its visible surface.
            # A spread-out residual can come from an inaccurately localized wall.
            if radius <= .80:
                detections.append((center, max(.18, radius+.07)))
        return detections

    def update(self, xyz, base_xy, now, prior_slack=0.):
        self.now = now
        self.points = np.empty((0, 3))
        detections = self.detect(xyz, base_xy, prior_slack)
        self.tracks = [t for t in self.tracks if now-t.seen <= TRACK_TTL]
        matched = set()
        if self.tracks and detections:
            delta = np.array([t.predict(now-t.seen) for t in self.tracks])[:, None] - np.array(
                [center for center, _ in detections])
            distances = np.linalg.norm(delta, axis=2)
            gate = np.array([.30 + 1.35*(now-t.seen) for t in self.tracks])[:, None]
            for row, col in zip(*linear_sum_assignment(np.where(distances <= gate, distances, 100.))):
                if distances[row, col] > gate[row, 0]:
                    continue
                track = self.tracks[row]
                center, radius = detections[col]
                dt = max(.08, now-track.seen)
                predicted = track.predict(dt)
                residual = center - predicted
                v = .84*track.velocity + .23*residual/dt
                track.velocity = v*min(1., 1.35/max(1e-6, np.linalg.norm(v)))
                track.xy = predicted + .72*residual
                track.radius = max(radius, .94*track.radius)
                track.seen = now
                track.hits += 1
                matched.add(col)
        for i, (center, radius) in enumerate(detections):
            if i not in matched:
                self.tracks.append(Track(center, radius, np.zeros(2), now))

    def centers(self, track, seconds):
        age = self.now-track.seen
        if track.hits < 3 or age > .30 or np.linalg.norm(track.velocity) < .13:
            return np.broadcast_to(track.predict(min(age, .30)) if track.hits >= 3 else track.xy,
                                   (*np.shape(seconds), 2))
        return track.predict(age+np.asarray(seconds))

    def cruise_limit(self, xy):
        if not self.tracks:
            return math.inf
        seconds = np.array([0., .4])
        clearance = min(np.linalg.norm(self.centers(t, seconds)-xy, axis=1).min()-t.radius-ROBOT_MARGIN
                        for t in self.tracks)
        # Keep braking distance short while passing a nearby actor, including
        # one whose speed is not yet observable from the available returns.
        return float(np.clip(.23+.49*(clearance-.18)/1.47, .23, .72))

    def safe(self, xy, prediction, dt):
        if not self.tracks:
            return True
        path = np.vstack([xy, prediction])
        times = dt*np.arange(len(path))
        for obstacle in self.tracks:
            rel = path-self.centers(obstacle, times)
            delta = np.diff(rel, axis=0)
            a = np.clip(-np.einsum("ij,ij->i", rel[:-1], delta) /
                        np.maximum(1e-12, np.einsum("ij,ij->i", delta, delta)), 0., 1.)
            closest = np.linalg.norm(rel[:-1]+a[:, None]*delta, axis=1)
            radius = obstacle.radius+ROBOT_MARGIN + .028*times[1:]
            if obstacle.hits < 3:
                radius += .20*(-np.expm1(-times[1:]/.4))
            if closest[0] < radius[0] and np.linalg.norm(rel[0]) < radius[0]:
                # When already in the margin, only accept trajectories that open
                # space on every step until clear. Never require driving through it.
                distance = np.linalg.norm(rel, axis=1)
                for k in range(len(closest)):
                    if distance[k] >= radius[k]:
                        break
                    if closest[k] < distance[k]-.001 or distance[k+1] <= distance[k]+.0005:
                        return False
                    closest[k] = radius[k]
            if np.any(closest < radius):
                return False
        return True

    def blocks_lane(self, a, b, lookahead=.8):
        a, b = np.asarray(a), np.asarray(b)
        v = b-a
        for obstacle in self.tracks:
            p = self.centers(obstacle, np.array([0., lookahead]))
            closest = a+np.clip((p-a)@v/max(v@v, 1e-9), 0., 1.)[:, None]*v
            if np.any(np.linalg.norm(p-closest, axis=1) < obstacle.radius+ROBOT_MARGIN):
                return True
        return False

    def yield_trajectory(self, xy, velocity):
        """Find a short escape in open space if braking in place is unsafe."""
        if not any(t.hits >= 2 and np.linalg.norm(xy-self.centers(t, 0.)) < 1.6 for t in self.tracks):
            return None
        terrain = self.terrain
        if terrain.covered(xy) is not None or not terrain.navigable(xy):
            return None

        dt = .1

        def rollout(target):
            v = velocity.copy()
            speeds = []
            for step in range(13):
                ref = target if step < 7 else 0.
                v = v+np.clip(ref-v, -.085, .085)
                speeds.append(v)
            return speeds[0], xy+np.cumsum(speeds, axis=0)*dt

        _, braking = rollout(0.)
        if self.safe(xy, braking, dt):
            return None
        lookahead = dt*np.arange(1, 14)
        centers = np.array([self.centers(t, lookahead) for t in self.tracks])
        radii = np.array([t.radius+ROBOT_MARGIN for t in self.tracks])
        clearance = lambda pred: np.min(np.linalg.norm(centers-pred, axis=2)-radii[:, None], axis=0)
        best, best_score = None, -math.inf
        for angle in np.linspace(0., 2*np.pi, 16, endpoint=False):
            v, pred = rollout(.40*np.array([math.cos(angle), math.sin(angle)]))
            if not self.safe(xy, pred, dt):
                continue
            if not all(terrain.segment(a, b, lambda p: terrain.navigable(p) and terrain.covered(p) is None)
                       for a, b in zip(np.vstack([xy, pred[:-1]]), pred)):
                continue
            gap = clearance(pred)
            score = .35*gap.min()+.65*gap.mean()
            if score > best_score:
                best, best_score = (v, pred), score
        return best

    def planning_cost(self, guards):
        cost = self.terrain.cost.copy()
        resolution = self.terrain.res
        for t in self.tracks:
            # A single frame must stop an unsafe local command. The planner
            # commits to detours only after another scan confirms occupancy.
            if t.hits < 2:
                continue
            p = self.centers(t, 0.)
            radius = t.radius+ROBOT_MARGIN+.025
            c, r = self.terrain.cell(p)
            cells = math.ceil((radius+.22)/resolution)
            area = (slice(max(0, r-cells), min(self.terrain.ny, r+cells+1)),
                    slice(max(0, c-cells), min(self.terrain.nx, c+cells+1)))
            distance = np.linalg.norm(self.grid_xy[area]-p, axis=2)
            belt = np.where(distance <= radius, 100,
                            np.where(distance <= radius+.22, 82-24*(distance-radius)/.22, 0))
            cost[area] = np.maximum(cost[area], belt).astype(np.int8)
        for gate in guards:
            along, side = gate.coordinates(self.grid_xy)
            cost[(np.abs(along) <= .18) & (np.abs(side) <= gate.width*.5)] = 100
        return cost
