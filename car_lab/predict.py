"""Track depth obstacles and compare short-horizon car trajectories."""
from dataclasses import dataclass, replace
from math import cos, inf, sin, tan

import numpy as np

STEP_S = 0.20
HORIZON_S = 3.0
CELL_M = 0.50
SIDE_M = 1.85
STOP_MPS2 = 3.5


@dataclass(frozen=True)
class Decision:
    mode: str
    offset: float
    speed: float
    ttc: float
    moving: int


def groups(points):
    cells, count = np.unique(np.floor(points / CELL_M).astype(int), axis=0, return_counts=True)
    remaining = set(map(tuple, cells[count >= 2]))
    while remaining:
        queue = [remaining.pop()]
        for x, y in queue:
            for other in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if other in remaining:
                    remaining.remove(other)
                    queue.append(other)
        yield (np.asarray(queue) + 0.5) * CELL_M


class Predictor:
    def __init__(self):
        self.stamp = None
        self.tracks = []
        self.static_cells = {}
        self.points = np.empty((0, 2))
        self.velocity = np.empty((0, 2))
        self.moving = 0
        self.offset = 0.0
        self.clear_frames = 0

    def observe(self, points, stamp, state=None):
        if self.stamp == stamp:
            return
        dt = (stamp - self.stamp) / 1e9 if self.stamp is not None else 0.0
        self.stamp = stamp
        observed = list(groups(points))
        centers = [cells.mean(axis=0) for cells in observed]
        velocities = np.zeros((len(centers), 2))
        motion_hits = np.zeros(len(centers), dtype=int)
        if 0.035 <= dt <= 0.5:
            pairs = []
            for i, center in enumerate(centers):
                for j, (old, speed, _, size) in enumerate(self.tracks):
                    change = center - old
                    if 0.4 * size <= len(observed[i]) <= 2.5 * size and np.linalg.norm(change) <= 0.25 + 15 * dt:
                        pairs.append((np.linalg.norm(change - speed * dt), i, j))
            taken = set()
            matched = set()
            for _, i, j in sorted(pairs):
                if i in matched or j in taken:
                    continue
                old, speed, hits, _ = self.tracks[j]
                shift = (centers[i] - old) / dt
                velocities[i] = 0.65 * speed + 0.35 * shift
                if np.linalg.norm(shift) > 0.75 and (not hits or shift @ speed > 0):
                    motion_hits[i] = min(3, hits + 1)
                matched.add(i)
                taken.add(j)
        # shortcut: constant velocity over 3 seconds, upgrade if traffic routinely turns or is occluded.
        moving = (motion_hits >= 2) & (np.linalg.norm(velocities, axis=1) > 0.90)
        self.tracks = list(zip(centers, velocities, motion_hits, map(len, observed), strict=True))
        stationary = {tuple(point) for cells, dynamic in zip(observed, moving, strict=True)
                      if not dynamic for point in cells}
        active = [cells for cells, dynamic in zip(observed, moving, strict=True) if dynamic]
        if state is not None:
            # Retain nearby static cells as they leave the forward camera during a pass.
            self.static_cells = {
                xy: seen for xy, seen in self.static_cells.items()
                if stamp - seen <= 1_700_000_000
                and (xy[0] - state.x)**2 + (xy[1] - state.y)**2 <= 9.0**2
            }
            self.static_cells.update(dict.fromkeys(stationary, stamp))
            for cells in active:
                for point in cells:
                    self.static_cells.pop(tuple(point), None)
            stationary = self.static_cells.keys()
        static = np.array(list(stationary)).reshape(-1, 2)
        self.points = np.concatenate([static, *active])
        dynamic_velocity = np.repeat(velocities[moving], [len(c) for c in active], axis=0)
        self.velocity = np.concatenate((np.zeros_like(static), dynamic_velocity))
        self.moving = int(moving.sum())

    def collision_time(self, route, state, s, target, offset, decel=STOP_MPS2):
        if not len(self.points):
            return inf
        for step in range(round(HORIZON_S / STEP_S) + 1):
            t = step * STEP_S
            delta = self.points + self.velocity * t - (state.x, state.y)
            forward = delta[:, 0] * cos(state.yaw) + delta[:, 1] * sin(state.yaw)
            side = delta[:, 1] * cos(state.yaw) - delta[:, 0] * sin(state.yaw)
            if ((forward >= -2.1) & (forward <= 2.65) & (abs(side) <= 1.22)).any():
                return t
            steering, _ = route.steer(state, s, offset)
            speed = state.speed + max(-decel * STEP_S, min(1.9 * STEP_S, target - state.speed))
            advance = (state.speed + speed) * 0.5 * STEP_S
            turn = advance * tan(steering * 0.61) / 2.75
            state = replace(state, x=state.x + advance * cos(state.yaw + turn/2),
                            y=state.y + advance * sin(state.yaw + turn/2), yaw=state.yaw + turn,
                            speed=speed)
            s, error = route.locate(state, s)
            if error > 2.6:
                return t + STEP_S
        return inf

    def choose(self, route, state, s, target, cruise):
        imminent = max(0.8, state.speed / STOP_MPS2 + 0.25)
        center = self.collision_time(route, state, s, target, 0.0)
        self.clear_frames = self.clear_frames + 1 if center == inf else 0
        if center != inf or (self.offset and self.clear_frames < 4):
            avoidance_speed = min(target, 4.0)
            sides = (self.offset,) if self.offset and abs(state.speed) > 0.35 else (-SIDE_M, SIDE_M)
            for side in sides:
                if self.collision_time(route, state, s, avoidance_speed, side) == inf:
                    self.offset = side
                    mode = "avoid_left" if side < 0 else "avoid_right"
                    return Decision(mode, side, avoidance_speed, center, self.moving)
        if center == inf:
            self.offset = 0.0
            mode = "curve" if target < cruise - 0.3 else "track"
            return Decision(mode, 0.0, target, center, self.moving)
        mode = "emergency_brake" if center <= imminent else "yield"
        return Decision(mode, self.offset, 0.0, center, self.moving)
