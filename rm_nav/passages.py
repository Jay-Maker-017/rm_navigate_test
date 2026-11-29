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
MIN_WALL_MARGIN = .025


@dataclass(frozen=True)
class Passage:
    name: str
    center: np.ndarray
    axis: np.ndarray
    lane: tuple[float, float]
    floor_ceiling: float
    roof_half_depth: float
    width: float
    early_align: bool = False
    measure_walls: bool = False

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
        # Protect the whole aligned chassis, including a margin for heading error.
        return self.roof_half_depth + ROBOT_HALF_WIDTH + .05

    def band(self, xy, extra=0.):
        x, y = self.coordinates(xy)
        return ((x >= self.lane[0]-extra) & (x <= self.lane[1]+extra)
                & (np.abs(y) <= PLAN_LATERAL+extra))

    def heading(self, direction):
        return math.atan2(direction*self.axis[1], direction*self.axis[0])

    def yaw_error(self, yaw):
        return abs(math.remainder(yaw-self.heading(1), math.pi/2))

    def footprint_halfspan(self, yaw):
        # Projection of a conservative square enclosing the CAD chassis.
        angle = self.yaw_error(yaw)
        return ROBOT_HALF_WIDTH*(math.cos(angle)+math.sin(angle))

    def wall_margin(self, xy, yaw, bounds):
        """Side clearance while the chassis footprint overlaps the measured posts."""
        along, side = self.coordinates(xy)
        halfspan = self.footprint_halfspan(yaw)
        begin, end, left, right = bounds
        if along+halfspan < begin or along-halfspan > end:
            return math.inf
        return float(min(side-left, right-side)-halfspan)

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
    def entry_distance(self):
        if self.passage.early_align:
            return abs(self.passage.lane[int(self.direction < 0)])
        return self.fold_distance

    @property
    def fold_distance(self):
        return self.passage.protected_depth + .13

    @property
    def release_distance(self):
        return self.passage.protected_depth + .015

    @property
    def entry(self):
        return self.passage.point(-self.direction*self.entry_distance)

    @property
    def fold_point(self):
        return self.passage.point(-self.direction*self.fold_distance)

    @property
    def exit(self):
        end = abs(self.passage.lane[int(self.direction > 0)])
        # On horizontal approaches, hold the heading through the original exit lane.
        distance = end if self.passage.early_align else min(self.release_distance + .15, end-.02)
        return self.passage.point(self.direction*distance)

    def progress(self, xy):
        return self.direction*self.passage.coordinates(xy)[0]

    @property
    def heading(self):
        return self.passage.heading(self.direction)

    def nearest_heading(self, yaw):
        """Latch the nearest heading with one pair of square edges along the lane."""
        return wrap(yaw + math.remainder(self.heading-yaw, math.pi/2))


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
        p = crossing.passage
        progress = crossing.progress(points)
        # Anchor the approach on the centreline, connecting from the outer portion
        # of the original plan rather than cutting a corner next to the side wall.
        entry_candidates = [j for j in range(i, start-1, -1)
                            if progress[j] <= -crossing.entry_distance+.075
                            and terrain.segment(points[j], crossing.entry)]
        exit_candidates = [j for j in range(i+1, len(points))
                           if progress[j] >= crossing.progress(crossing.exit)-.075
                           and terrain.segment(crossing.exit, points[j])]
        # Allow a start or goal just outside the protected zone.
        if (not entry_candidates and progress[start] < -p.protected_depth
                and terrain.segment(points[start], crossing.entry)):
            entry_candidates = [start]
        if (not exit_candidates and progress[-1] > p.protected_depth
                and terrain.segment(crossing.exit, points[-1])):
            exit_candidates = [len(points)-1]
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
