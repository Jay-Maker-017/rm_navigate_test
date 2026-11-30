"""Conservative 2.5-D terrain: missing support, steepness, steps, and footprint clearance."""

import numpy as np
from scipy import ndimage

from .common import ASSETS, ROBOT
from .passages import PASSAGES, PROFILE, PLAN_LATERAL


def step_limit(shape, resolution, origin):
    if origin is None:
        return ROBOT["max_step_m"]
    rows, cols = shape
    x = origin[0] + resolution * (np.arange(cols) + .5)
    y = origin[1] + resolution * (np.arange(rows) + .5)
    limit = np.full(shape, ROBOT["max_step_m"])
    for section in ROBOT["wave_sections"]:
        xmin, ymin, xmax, ymax = section["bounds_xy"]
        inside = ((xmin <= x) & (x <= xmax))[None, :] & ((ymin <= y) & (y <= ymax))[:, None]
        limit[inside] = section["max_step_m"]
    return limit


def classify(z, resolution, origin=None):
    valid = np.isfinite(z)
    pad = np.pad(z, 1, constant_values=np.nan)
    offsets = [pad[1+dy:1+dy+z.shape[0], 1+dx:1+dx+z.shape[1]]
               for dy, dx in ((0,-1), (0,1), (-1,0), (1,0))]
    with np.errstate(invalid="ignore"):
        step = np.maximum.reduce([np.abs(z - other) for other in offsets])
        sx = (offsets[1] - offsets[0]) / (2*resolution)
        sy = (offsets[3] - offsets[2]) / (2*resolution)
        slope = np.rad2deg(np.arctan(np.hypot(sx, sy)))
    blocked = (~valid | ~np.isfinite(step) | (step > step_limit(z.shape, resolution, origin)) |
               (slope > ROBOT["max_slope_degrees"]))
    clear = ndimage.distance_transform_edt(~blocked) * resolution
    labels, _ = ndimage.label(clear >= ROBOT["planning_radius"])
    return slope, step, blocked, clear, labels


class Terrain:
    def __init__(self, filename=ASSETS / "terrain.npz"):
        with np.load(filename) as d:
            self.z = d["z"]
            self.origin, self.res = d["origin"], float(d["resolution"])
        result = classify(self.z, self.res, self.origin)
        self.slope, self.step, self.blocked, self.clear, self.labels = result
        self.ny, self.nx = self.z.shape
        if not self.labels.any():
            raise ValueError("No traversable component in terrain")
        self.free = self.labels > 0
        self.cost = np.where(self.free, np.round(70*np.exp(-2.3*np.maximum(
            self.clear - ROBOT["planning_radius"], 0)) + 20*np.nan_to_num(
            self.slope, nan=0)/ROBOT["max_slope_degrees"]), 100).astype(np.int8)
        self.gy, self.gx = np.gradient(self.z, self.res)
        self.passages = ()
        self.profiles = {}
        self.wall_bounds = {}
        if PROFILE.exists():
            with np.load(PROFILE) as profile:
                self.passages = PASSAGES
                grid = self.origin + self.res * (np.stack(np.meshgrid(np.arange(self.nx), np.arange(self.ny)), axis=-1) + .5)
                for p in self.passages:
                    z = profile[p.name]
                    d = profile[p.name+"_along"]
                    s = profile[p.name+"_side"]
                    gd, gs = np.gradient(z, d, s)
                    self.profiles[p.name] = (d, s, z, gd, gs)
                    if p.measure_walls:
                        self.wall_bounds[p.name] = tuple(profile[p.name+"_walls"])
                    band = p.band(grid)
                    self.free |= band
                    if p.measure_walls:
                        _, side = p.coordinates(grid[band])
                        self.cost[band] = np.round(38 + 150*np.abs(side)).astype(np.int8)
                    else:
                        self.cost[band] = 38
                    # Narrow traversable strip in centre coordinates. Passage control
                    # and the simulator check measured posture before entering its roof.
                    self.clear[band] = np.maximum(self.clear[band], .43)
            self.labels, _ = ndimage.label(self.free)

    def covered(self, xy):
        for p in self.passages:
            u, v = p.coordinates(xy)
            if abs(u) <= p.protected_depth and abs(v) < p.width*.5:
                return p
        return None

    def road_wall_margin(self, xy, yaw):
        for p in self.passages:
            if p.measure_walls:
                u, v = p.coordinates(xy)
                # Outside the portal strip, the ordinary terrain footprint applies.
                if abs(u) < .65 and abs(v) <= p.width*.5:
                    return p.wall_margin(xy, yaw, self.wall_bounds[p.name])
        return np.inf

    def in_low_lane(self, xy):
        for p in self.passages:
            along, side = p.coordinates(xy)
            reach = p.width*.5 if p.measure_walls else PLAN_LATERAL+.05
            if abs(along) < p.protected_depth and abs(side) <= reach:
                return True
        return False

    def cell(self, xy):
        return np.floor((np.asarray(xy) - self.origin) / self.res).astype(int)

    def xy(self, col, row):
        return self.origin + self.res * (np.array([col, row]) + 0.5)

    def inside(self, col, row):
        return 0 <= col < self.nx and 0 <= row < self.ny

    def component(self, xy):
        c, r = self.cell(xy)
        return self.labels[r, c] if self.inside(c, r) else 0

    def navigable(self, xy):
        c, r = self.cell(xy)
        return self.inside(c, r) and self.free[r, c]

    def passable(self, xy):
        c, r = self.cell(xy)
        return self.inside(c, r) and self.clear[r, c] >= ROBOT["footprint_radius"]

    def ground(self, xy):
        for p in self.passages:
            if p.band(xy, extra=.115):
                a, b = p.coordinates(xy)
                d, s, *values = self.profiles[p.name]
                coords = [[(a-d[0])/(d[1]-d[0])], [(b-s[0])/(s[1]-s[0])]]
                z, dz, ds = [ndimage.map_coordinates(v, coords, order=1, mode="nearest")[0]
                              for v in values]
                return np.r_[z, dz*p.axis+ds*p.side]
        coords = ((np.asarray(xy) - self.origin) / self.res - 0.5)[::-1, None]
        vals = [ndimage.map_coordinates(a, coords, order=1, mode="nearest")[0]
                for a in (self.z, self.gx, self.gy)]
        return np.nan_to_num(vals)

    def segment(self, a, b, check=None):
        check = check or self.navigable
        n = max(1, int(np.ceil(np.linalg.norm(np.asarray(a) - b) / (self.res * .4))))
        return all(check(x) for x in np.linspace(a, b, n + 1))

    def snap(self, target, limit):
        rows, cols = np.nonzero(self.free)
        points = self.origin + self.res * (np.column_stack((cols, rows)) + .5)
        i = np.argmin(np.sum((points - target)**2, axis=1))
        return points[i] if np.linalg.norm(points[i] - target) <= limit else None


class PlanningGrid:
    """One snapshot of the static terrain and the planner's transient overlay."""
    def __init__(self, terrain, cost):
        self.terrain = terrain
        self.cost = cost
        self.res, self.passages = terrain.res, terrain.passages

    def navigable(self, xy):
        c, r = self.terrain.cell(xy)
        return self.terrain.inside(c, r) and self.cost[r, c] < 100

    def segment(self, a, b):
        return self.terrain.segment(a, b, self.navigable)
