"""Refine the GICP proposal in the gravity-aligned RM27 map.

Repeated wave ridges can leave GICP in a locally plausible but shifted fit.
Score nearby hypotheses against the CAD prior before exposing the correction.
"""
import numpy as np

from .common import planar, rigid


def bounded_grid(radius, spacing):
    i = np.arange(-radius, radius+spacing*.5, spacing)
    x, y = np.meshgrid(i, i)
    return np.stack((x.ravel(), y.ravel(), np.zeros(x.size)), axis=1)


INITIAL = bounded_grid(.48, .08)
TRACKING = bounded_grid(.18, .06)


def yaw_of(r):
    return np.arctan2(r[1, 0], r[0, 0])


class PriorAlignment:
    def __init__(self, tree):
        self.tree = tree
        self.previous = None

    def solve(self, cloud, proposal):
        cloud = cloud[::max(1, len(cloud)//260)]
        pivot = np.mean(cloud, axis=0)
        centered = cloud - pivot
        candidates = []
        old = self.previous
        seeds = (proposal,) if old is None else (old, proposal)
        grid = INITIAL if old is None else TRACKING
        for seed in seeds:
            yaw = yaw_of(seed[:3, :3])
            xyz = pivot @ seed[:3, :3].T + seed[:3, 3]
            for da in np.deg2rad([-2., 0., 2.] if old is None else [0.]):
                r = planar(yaw+da)
                points = centered @ r.T + xyz
                distances, _ = self.tree.query((points[None] + grid[:, None]).reshape(-1, 3))
                losses = np.mean(np.minimum(distances.reshape(len(grid), -1), .16), axis=1)
                for i in np.argsort(losses)[:3]:
                    candidates.append((losses[i], r, xyz+grid[i]))

        best = (np.inf, None)
        for _, r, xyz in sorted(candidates, key=lambda c: c[0])[:4]:
            for _ in range(8):
                points = centered @ r.T + xyz
                d, ids = self.tree.query(points)
                w = 1. / (1. + (d/.048)**2)
                w /= w.sum()
                target = self.tree.data[ids]
                a = points - w @ points
                b = target - w @ target
                dot = np.sum(w*(a[:, 0]*b[:, 0]+a[:, 1]*b[:, 1]))
                cross = np.sum(w*(a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]))
                dr = planar(np.clip(np.arctan2(cross, dot), -.045, .045))
                r = dr @ r
                xyz += np.clip(w @ (target-points), -.075, .075)
            distances, _ = self.tree.query(centered @ r.T + xyz)
            loss = np.mean(np.minimum(distances, .16))
            m = rigid(r, xyz - r @ pivot)
            if old is not None:
                # During motion, prefer a continuous fit when residuals are nearly tied.
                shift = np.linalg.norm((m[:3, 3]+m[:3, :3] @ pivot) -
                                       (old[:3, 3]+old[:3, :3] @ pivot))
                loss += .025 * shift
            if loss < best[0]:
                best = (loss, m)
        self.previous = best[1]
        return self.previous
