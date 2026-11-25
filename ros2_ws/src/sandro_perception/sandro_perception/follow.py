"""Something to follow: the nearest thing standing in front of the robot, kept track of.

Plain numpy, no ROS. The camera sits 0.35 m up and looks down: of a person it sees the
legs, so this cannot tell a person from a chair. It takes what stands in a gate straight
ahead of the robot (walk in front of it), and then keeps to that thing as it moves, by
where it was a moment ago: the points of each depth image that stand `low_m` to `high_m`
above the floor, within `radius_m` of the target's last place. A thing wider than
`max_width_m` (a wall, a sofa) is not taken. Unseen for `lost_s`, the target is dropped
and the next thing in the gate is taken.

The points are those height_profile.py keeps of an image (its floor frame, the map's
band and window): the target is followed up to about 1.7 m ahead.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Settings:
    low_m: float = 0.12             # the heights above the floor that count as standing there
    high_m: float = 0.45
    gate_near_m: float = 0.35       # where a new target is taken: this far ahead of the wheels,
    gate_far_m: float = 1.6
    gate_half_m: float = 0.35       # and this far to either side
    radius_m: float = 0.30          # a target's points: this near its last place
    min_points: int = 25            # of an image, to take a target; half as many keep it
    max_width_m: float = 0.7        # wider than this is a wall
    blend: float = 0.6              # weight of a new image on the target's place
    lost_s: float = 1.0


class Follower:
    def __init__(self, settings: Settings | None = None) -> None:
        self.s = settings or Settings()
        self.place = None               # (x, y) in the floor frame
        self.seen = -math.inf

    def update(self, t: float, points: np.ndarray, floor: float, x: float, y: float, yaw: float) -> None:
        """One image's points [n, 3] in the floor frame, the floor's height under the robot
        and where the robot is (the axle midpoint and its heading)."""
        s = self.s
        if self.place is not None and t - self.seen > s.lost_s:
            self.place = None
        z = points[:, 2] - floor
        standing = points[(z > s.low_m) & (z < s.high_m), :2]
        if len(standing) < s.min_points // 2:
            return
        if self.place is not None:
            near = standing[np.hypot(standing[:, 0] - self.place[0], standing[:, 1] - self.place[1]) < s.radius_m]
            if len(near) >= s.min_points // 2:
                centre = np.median(near, axis=0)
                self.place = (1.0 - s.blend) * np.asarray(self.place) + s.blend * centre
                self.seen = t
            return
        c, sn = math.cos(yaw), math.sin(yaw)
        ahead = (standing[:, 0] - x) * c + (standing[:, 1] - y) * sn
        left = -(standing[:, 0] - x) * sn + (standing[:, 1] - y) * c
        gate = (ahead > s.gate_near_m) & (ahead < s.gate_far_m) & (np.abs(left) < s.gate_half_m)
        if gate.sum() < s.min_points:
            return
        # The nearest of them and what stands with it.
        nearest = np.argmin(np.where(gate, ahead, np.inf))
        thing = np.hypot(ahead - ahead[nearest], left - left[nearest]) < s.radius_m
        if thing.sum() < s.min_points or np.ptp(left[thing]) > s.max_width_m:
            return
        # Anything standing just beside it makes it wider than it looks in the gate.
        beside = (np.abs(ahead - ahead[nearest]) < 0.15) & (np.abs(left - left[nearest]) < s.max_width_m)
        if np.ptp(left[beside]) > s.max_width_m:
            return
        self.place = np.median(standing[thing], axis=0)
        self.seen = t

    def target(self, t: float, x: float, y: float, yaw: float):
        """(range m, bearing rad to the left) of the target from the robot, or None."""
        if self.place is None or t - self.seen > self.s.lost_s:
            return None
        dx, dy = self.place[0] - x, self.place[1] - y
        return math.hypot(dx, dy), math.remainder(math.atan2(dy, dx) - yaw, 2.0 * math.pi)
