"""Something to follow: the nearest thing standing in front of the robot, kept track of.

Plain numpy, no ROS. The camera sits 0.35 m up and looks down: of a person it sees the
legs, so this cannot tell a person from a chair. It takes what stands in a gate straight
ahead of the robot (walk in front of it), and then keeps to that thing as it moves:

  - Each depth image gives the points that stand `low_m` to `high_m` above the floor.
    The target's are those near where it is expected now: where it was, moved on at
    the speed it had. Its place is the middle of them, found in two passes so that
    something else standing near does not drag it.
  - Its velocity over the floor is kept (smoothed): `target()` gives the speed at which
    it walks away from the robot, so the robot can keep pace instead of lagging.
  - Unseen, it is still reported where it was last seen, with how long ago (`age`):
    the robot turns to look there. The search widens with the time unseen. After
    `search_s` it is dropped; the next thing in the gate is taken, and one standing in
    the gate is taken already after `regate_s`.
  - A thing wider than `max_width_m` (a wall, a sofa) is not taken, and while the target
    stands against one its place is not updated from the merged points.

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
    radius_m: float = 0.30          # a target's points: this near where it is expected
    core_m: float = 0.20            # its place: the middle of those this near the first middle
    widen_m_s: float = 0.3          # the search widens by this much per second unseen,
    widen_max_m: float = 0.6        # up to this radius
    min_points: int = 25            # of an image, to take a target; half as many keep it
    max_width_m: float = 0.7        # wider than this is a wall
    blend: float = 0.6              # weight of a new image on the target's place
    velocity_blend: float = 0.35    # and on its velocity
    max_speed_m_s: float = 2.0      # a target does not move faster than this
    predict_s: float = 0.5          # it is expected to move on at its speed for this long unseen
    regate_s: float = 0.5           # unseen this long, something in the gate is taken instead
    search_s: float = 3.0           # unseen this long, the target is dropped


class Follower:
    def __init__(self, settings: Settings | None = None) -> None:
        self.s = settings or Settings()
        self.place = None               # (x, y) in the floor frame, where it was last seen
        self.velocity = np.zeros(2)     # over the floor, m/s
        self.seen = -math.inf

    def expected(self, t: float) -> np.ndarray:
        """Where the target should be at time t."""
        return self.place + self.velocity * min(max(t - self.seen, 0.0), self.s.predict_s)

    def update(self, t: float, points: np.ndarray, floor: float, x: float, y: float, yaw: float) -> None:
        """One image's points [n, 3] in the floor frame, the floor's height under the robot
        and where the robot is (the axle midpoint and its heading)."""
        s = self.s
        if self.place is not None and t - self.seen > s.search_s:
            self.place = None
        z = points[:, 2] - floor
        standing = points[(z > s.low_m) & (z < s.high_m), :2]
        if len(standing) < s.min_points // 2:
            return
        c, sn = math.cos(yaw), math.sin(yaw)
        if self.place is not None and self._track(t, standing, c, sn):
            return
        if self.place is not None and t - self.seen < s.regate_s:
            return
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
        self.velocity = np.zeros(2)
        self.seen = t

    def _track(self, t: float, standing: np.ndarray, c: float, sn: float) -> bool:
        """The target among the standing points, near where it is expected; False when it is not there."""
        s = self.s
        unseen = t - self.seen
        expected = self.expected(t)
        reach = min(s.radius_m + s.widen_m_s * max(0.0, unseen - 0.1), s.widen_max_m)
        offset = standing - expected
        near = standing[np.hypot(offset[:, 0], offset[:, 1]) < reach]
        if len(near) < s.min_points // 2:
            return False
        middle = np.median(near, axis=0)
        core = near[np.hypot(near[:, 0] - middle[0], near[:, 1] - middle[1]) < s.core_m]
        if len(core) < s.min_points // 2:
            core = near
        # Standing against a wall its points merge with the wall's: wider than a target is,
        # across the robot's view. Its place is then kept, not dragged along the wall.
        across = -(near[:, 0] - middle[0]) * sn + (near[:, 1] - middle[1]) * c
        if np.ptp(across) > s.max_width_m and len(near) > 4 * len(core):
            self.seen = t
            return True
        centre = np.median(core, axis=0)
        new = (1.0 - s.blend) * expected + s.blend * centre
        if 0.0 < unseen < 1.0:
            velocity = (new - self.place) / unseen
            speed = float(np.hypot(*velocity))
            if speed > s.max_speed_m_s:
                velocity *= s.max_speed_m_s / speed
            self.velocity = (1.0 - s.velocity_blend) * self.velocity + s.velocity_blend * velocity
        else:
            self.velocity = np.zeros(2)
        self.place, self.seen = new, t
        return True

    def target(self, t: float, x: float, y: float, yaw: float):
        """(range m, bearing rad to the left, speed away m/s, age s) of the target from the
        robot: the speed at which it moves away over the floor along the line to it, and
        how long ago it was last seen. None when there is none."""
        if self.place is None or t - self.seen > self.s.search_s:
            return None
        age = max(0.0, t - self.seen)
        dx, dy = self.place[0] - x, self.place[1] - y
        distance = math.hypot(dx, dy)
        away = 0.0
        if distance > 1e-6 and age < self.s.predict_s:
            away = float(self.velocity[0] * dx + self.velocity[1] * dy) / distance
        return distance, math.remainder(math.atan2(dy, dx) - yaw, 2.0 * math.pi), away, age
