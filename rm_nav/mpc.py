"""Finite-horizon omni MPC with acceleration and terrain-constrained predictions."""
import numpy as np
import osqp
from scipy import sparse

from .common import ROBOT

OPEN_CRUISE = .86  # m/s; passage and close-obstacle limits are separate.


class Route:
    def __init__(self, points, terrain, *, simplify=True):
        self.points = np.asarray(points)
        if simplify:
            self.points = self.simplify(self.points, terrain)
        self.segs = np.diff(self.points, axis=0)
        self.lengths = np.linalg.norm(self.segs, axis=1)
        self.arc = np.r_[0, np.cumsum(self.lengths)]
        self.cursor = 0.

    @staticmethod
    def simplify(points, terrain):
        keep = [points[0]]
        i = 0
        while i < len(points) - 1:
            j = min(len(points)-1, i+32)
            while j > i+1 and not terrain.segment(points[i], points[j]):
                j -= 1
            if not terrain.segment(points[i], points[j]):
                raise ValueError("NavFn path crosses a blocked cell")
            if np.linalg.norm(points[j] - keep[-1]) > 1e-5:
                keep.append(points[j])
            i = j
        return np.array(keep)

    def nearest(self, point):
        if not len(self.segs):
            return 0.
        d = point - self.points[:-1]
        frac = np.clip(np.einsum("ij,ij->i", d, self.segs) / self.lengths**2, 0., 1.)
        near = self.points[:-1] + frac[:, None]*self.segs
        s = self.arc[:-1] + frac*self.lengths
        err = np.sum((near-point)**2, axis=1)
        err[(s < self.cursor-.35) | (s > self.cursor+2.0)] = np.inf
        if np.isfinite(err).any():
            self.cursor = max(self.cursor, float(s[np.argmin(err)]))
        return self.cursor

    def reference(self, query):
        return np.column_stack([np.interp(query, self.arc, p) for p in self.points.T])


class OmniMPC:
    dt = .1
    steps = 14
    max_v = .95
    max_a = .85

    def __init__(self, terrain):
        self.terrain = terrain
        n = self.steps
        self.integrate = np.tril(np.ones((n, n)))*self.dt
        diff = np.eye(n) - np.eye(n, k=-1)
        self.S = np.kron(self.integrate, np.eye(2))
        self.D = np.kron(diff, np.eye(2))
        self.W = np.repeat(np.linspace(8., 15., n), 2)
        p = 2*(self.S.T @ (self.W[:, None]*self.S) + .4*np.eye(2*n) + 1.35*self.D.T @ self.D)
        a = sparse.csc_matrix(np.vstack([np.eye(2*n), self.D, self.S]))
        self.solver = osqp.OSQP()
        self.solver.setup(P=sparse.csc_matrix(np.triu(p)), q=np.zeros(2*n), A=a,
                          l=np.full(6*n, -1.), u=np.full(6*n, 1.),
                          verbose=False, max_iter=1500, eps_abs=1e-4, eps_rel=1e-4)
        self.reset()

    def reset(self):
        self.last = np.zeros(2)
        self.solver.warm_start(x=np.zeros(self.steps*2), y=np.zeros(self.steps*6))

    def command(self, route, xy, cruise=OPEN_CRUISE, obstacles=None):
        s = route.nearest(xy)
        rem = max(0., route.arc[-1] - s)
        n = self.steps
        delta = self.max_a*self.dt
        last = self.last.copy()
        d = np.zeros(2*n)
        d[:2] = last
        for scale in (1., .55, .25):
            speed = min(cruise, max(.13, np.sqrt(rem*.68))) * scale
            ref = route.reference(s + self.dt*speed*np.arange(1, n+1))
            prev = np.vstack([route.reference([s]), ref[:-1]])
            vel = (ref-prev)/self.dt
            # Use square bounds inside a disk about each reference. The segment check
            # below also checks intermediate points against the rasterized footprint.
            cells = np.array([self.terrain.cell(x) for x in ref])
            clearance = self.terrain.clear[cells[:, 1], cells[:, 0]]
            room = np.clip((clearance - ROBOT["footprint_radius"] - .035)/np.sqrt(2), .045, .34)
            lo, hi = ref - room[:, None], ref + room[:, None]
            # Allow convergence when the robot starts outside a narrow corridor.
            relax = np.maximum(np.max(np.abs(xy - prev[0])) - room, 0.)
            taper = np.linspace(.96, .02, n)
            lo -= (relax*taper)[:, None]
            hi += (relax*taper)[:, None]
            q = -2*(self.S.T @ (self.W*(ref - xy).ravel()) + .4*vel.ravel() + 1.35*self.D.T @ d)
            # Axis speed limits imply at most max_v*sqrt(2); the route reference sets the requested cruise speed.
            cap = self.max_v
            self.solver.update(q=q, l=np.r_[np.full(2*n, -cap), d-delta, (lo-xy).ravel()],
                               u=np.r_[np.full(2*n, cap), d+delta, (hi-xy).ravel()])
            opt = self.solver.solve(raise_error=False)
            if opt.info.status_val not in (1, 2):
                continue
            pred = xy + (self.S @ opt.x).reshape(n, 2)
            if obstacles is not None and not obstacles.safe(xy, pred, self.dt):
                continue
            if all(self.terrain.segment(a, b, self.terrain.passable)
                   for a, b in zip(np.vstack((xy, pred[:-1])), pred)):
                self.last = opt.x[:2].copy()
                return self.last, pred
        self.reset()
        return self.last, None
