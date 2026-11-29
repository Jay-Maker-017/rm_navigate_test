"""The six low RM27 passages, in the common map frame (metres)."""
from dataclasses import dataclass
import json
import math

import numpy as np

from .common import ASSETS, ROOT
from .gimbal import FOLDED_ANGLE, TUCK_YAW, wrap

PLAN_LATERAL = .099
ROBOT_HALF_WIDTH = .295  # existing GuiBu CAD export
MAX_GIMBAL_ERROR = math.radians(2.5)
MAX_HEADING_ERROR = math.radians(7)


@dataclass(frozen=True)
class Passage:
    name: str
    center: np.ndarray
    axis: np.ndarray
    staging: tuple[float, float]
    floor_ceiling: float
    roof_half_depth: float
    width: float

    @property
    def side(self):
        return np.array([-self.axis[1], self.axis[0]])

    def coordinates(self, xy):
        delta = np.asarray(xy) - self.center
        return delta @ self.axis, delta @ self.side

    def point(self, distance, lateral=0.):
        return self.center + np.asarray(distance)[..., None]*self.axis + np.asarray(lateral)[..., None]*self.side

    @property
    def protected_depth(self):
        # Includes the chassis overhang and stops before rotating/unfolding.
        return self.roof_half_depth + ROBOT_HALF_WIDTH + .07

    def band(self, xy, extra=0.):
        x, y = self.coordinates(xy)
        return ((x >= self.staging[0]-extra) & (x <= self.staging[1]+extra)
                & (np.abs(y) <= PLAN_LATERAL+extra))

    def heading(self, direction):
        return math.atan2(direction*self.axis[1], direction*self.axis[0])

    def ready(self, joints):
        (yaw, yaw_rate), (roll, roll_rate), (tuck, tuck_rate) = joints
        return (abs(wrap(yaw)) <= MAX_GIMBAL_ERROR and abs(yaw_rate) < .12
                and abs(roll-FOLDED_ANGLE) < math.radians(2.) and abs(roll_rate) < .12
                and abs(tuck-TUCK_YAW) < math.radians(3.) and abs(tuck_rate) < .15)


PASSAGES = tuple(Passage(**(p | {"center": np.array(p["center"]), "axis": np.array(p["axis"])}))
                 for p in json.loads((ROOT / "config/passages.json").read_text()))
PROFILE = ASSETS / "passages.npz"


@dataclass(frozen=True)
class Crossing:
    passage: Passage
    direction: int

    @property
    def entry(self):
        return self.passage.point(self.passage.staging[int(self.direction < 0)])

    @property
    def exit(self):
        return self.passage.point(self.passage.staging[int(self.direction > 0)])

    @property
    def heading(self):
        return self.passage.heading(self.direction)


def split_route(points, terrain):
    """Replace each NavFn crossing with an approach, a centreline and an exit."""
    points = np.asarray(points)
    hits = []
    for passage in terrain.passages:
        along, side = passage.coordinates(points)
        for i in np.flatnonzero((along[:-1] <= 0) != (along[1:] <= 0)):
            f = -along[i]/(along[i+1]-along[i])
            if abs(side[i]+f*(side[i+1]-side[i])) <= PLAN_LATERAL + terrain.res:
                hits.append((i, Crossing(passage, 1 if along[i+1] > 0 else -1)))
    result = []
    start = 0
    previous_exit = None
    for i, crossing in sorted(hits, key=lambda h: h[0]):
        if i < start:
            raise ValueError("Overlapping passage approaches")
        p, direction = crossing.passage, crossing.direction
        progress, _ = p.coordinates(points)
        progress *= direction
        entry_at, _ = p.coordinates(crossing.entry)
        exit_at, _ = p.coordinates(crossing.exit)
        # Anchor the approach on the centreline, connecting from the outer portion
        # of the original plan rather than cutting a corner next to the side wall.
        entry_candidates = [j for j in range(i, start-1, -1)
                            if progress[j] <= direction*entry_at+.075
                            and terrain.segment(points[j], crossing.entry)]
        exit_candidates = [j for j in range(i+1, len(points))
                           if progress[j] >= direction*exit_at-.075
                           and terrain.segment(crossing.exit, points[j])]
        if not entry_candidates or not exit_candidates:
            raise ValueError(f"Unsafe approach or exit for {p.name}")
        result.append(np.vstack((points[start:entry_candidates[0]+1], crossing.entry))
                      if previous_exit is None else
                      np.vstack((previous_exit, points[start:entry_candidates[0]+1], crossing.entry)))
        result.append(crossing)
        previous_exit = crossing.exit
        start = exit_candidates[0]
    result.append(points[start:] if previous_exit is None else np.vstack((previous_exit, points[start:])))
    return result
