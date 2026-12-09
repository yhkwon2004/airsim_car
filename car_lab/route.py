"""Track distance and steering on a surveyed closed road path."""
from math import atan, cos, sin
from pathlib import Path
import json

import numpy as np

DEFAULT_ROUTE = Path(__file__).resolve().parents[1] / "neighborhood.json"


class Route:
    def __init__(self, file=DEFAULT_ROUTE):
        layout = json.loads(file.read_text(encoding="utf-8"))
        self.name = layout["name"]
        self.points = np.asarray(layout["points_ned_m"], dtype=float)
        if (self.points.ndim != 2 or self.points.shape[1] != 2 or len(self.points) < 4
                or not np.isfinite(self.points).all()):
            raise ValueError("Expected a closed route with at least four finite NED points")
        self.edges = np.roll(self.points, -1, axis=0) - self.points
        self.lengths = np.linalg.norm(self.edges, axis=1)
        if min(self.lengths) < 0.05:
            raise ValueError("The route contains repeated or indistinguishable points")
        self.starts = np.r_[0.0, np.cumsum(self.lengths)]
        self.length = float(self.starts[-1])

    def at(self, distance):
        s = distance % self.length
        i = self.starts.searchsorted(s, side="right") - 1
        return self.points[i] + self.edges[i] * ((s - self.starts[i]) / self.lengths[i])

    def locate(self, state, previous=None):
        position = np.array((state.x, state.y))
        fraction = np.clip(np.sum((position - self.points) * self.edges, axis=1) / self.lengths**2, 0, 1)
        s = self.starts[:-1] + self.lengths * fraction
        errors = np.linalg.norm(position - self.points - self.edges*fraction[:, None], axis=1)
        if previous is None:
            forward = np.array((cos(state.yaw), sin(state.yaw)))
            eligible = self.edges @ forward >= self.lengths * 0.55
        else:
            s = s + self.length * np.round((previous - s) / self.length)
            eligible = (s >= previous - 4.0) & (s <= previous + 12.0)
        if not eligible.any():
            raise RuntimeError("The car is outside the local route search window")
        best = np.where(eligible, errors, np.inf).argmin()
        return float(s[best]), float(errors[best])

    def steer(self, state, s, offset=0.0):
        lookahead = 2.7 + 0.46 * state.speed
        aim = s + lookahead
        target = self.at(aim)
        if offset:
            dx, dy = self.at(aim + 0.5) - self.at(aim - 0.5)
            target += offset * np.array((-dy, dx)) / np.hypot(dx, dy)
        delta = target - (state.x, state.y)
        right = -sin(state.yaw) * delta[0] + cos(state.yaw) * delta[1]
        curvature = 2 * right / max(float(delta @ delta), 0.25)
        steering = float(np.clip(atan(2.75 * curvature) / 0.61, -0.92, 0.92))
        return steering, curvature

    def target_speed(self, s, cruise):
        distance = np.array((2.0, 6.0, 10.0, 15.0))
        points = np.array([self.at(s + d) for d in [0.0, *distance]])
        vectors = np.diff(points, axis=0)
        headings = np.unwrap(np.arctan2(vectors[:, 1], vectors[:, 0]))
        curvature = max(np.abs(np.diff(headings) / [3.0, 4.0, 4.5]))
        return min(cruise, max(2.25, float(np.sqrt(1.55 / max(curvature, 0.001)))))
