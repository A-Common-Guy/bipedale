"""Driving along a path drawn on the world map (no ROS in here).

The page draws a line on the World view and holds a button; while it is held
the panel moves the left stick so the robot follows the line (touch.py plays
it as it plays a routine). So joy_teleop sees a gamepad: its deadman, the
running controller's stick limits, the drive assist and the cliff guard all
apply, and lifting the finger stops the robot as it stops any drive.

The follower steers by where the robot is in the map frame (the odometry
moved by the perception node's map -> odom correction): it aims at the point
of the path `lookahead_m` ahead of the closest one, turns on the spot when
that is far off its heading, slows into the end and stops there. Its output
is stick positions, not speeds: full stick means what the running controller
makes of it, and the pose closes the loop whatever that is.

It stops, and says why, when it does not know where the robot is: no fresh
pose, a robot the map has not found (after a loaded map), or one that is
`off_path_m` away from the line (carried, or the map jumped).
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, fields


@dataclass
class Settings:
    lookahead_m: float = 0.35
    goal_m: float = 0.12            # this close to the end is there
    forward: float = 0.5            # left stick forward on a straight, of 1
    forward_min: float = 0.22       # and at least this while it drives: less may not move a balancing robot
    slow_end_m: float = 0.6         # slowing down over this distance into the end
    turn_per_rad: float = 1.1       # stick per rad of heading error
    turn_max: float = 0.7
    turn_min: float = 0.2           # on the spot, at least this: less may not turn it
    spot_rad: float = 0.9           # beyond this heading error: turn on the spot
    aligned_rad: float = 0.08       # heading error that is none
    slew_per_s: float = 2.5         # how fast a stick moves
    off_path_m: float = 0.8
    pose_max_age_s: float = 0.5
    step_m: float = 0.05            # the path is resampled to this
    max_length_m: float = 80.0
    min_length_m: float = 0.2

    @classmethod
    def from_config(cls, cfg: dict | None) -> "Settings":
        known = {f.name for f in fields(cls)}
        return cls(**{k: float(v) for k, v in (cfg or {}).items() if k in known})


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def resample(points, step: float) -> list[tuple[float, float]]:
    """The polyline with a point every `step` m, its ends kept."""
    out: list[tuple[float, float]] = []
    carry = 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        length = math.hypot(bx - ax, by - ay)
        if length < 1e-9:
            continue
        if not out:
            out.append((ax, ay))
        d = step - carry
        while d <= length:
            out.append((ax + (bx - ax) * d / length, ay + (by - ay) * d / length))
            d += step
        carry = length - (d - step)
    if out and points and math.hypot(out[-1][0] - points[-1][0], out[-1][1] - points[-1][1]) > 1e-6:
        out.append((float(points[-1][0]), float(points[-1][1])))
    return out


class Follower:
    """pose() gives the robot in the map frame: {x, y, yaw (rad), age_s, localized} or None."""

    def __init__(self, pose, settings: Settings | None = None, clock=time.monotonic) -> None:
        self.pose, self.s, self.clock = pose, settings or Settings(), clock
        self.lock = threading.Lock()
        self.points: list[tuple[float, float]] = []
        self.along: list[float] = []          # distance along the path of each point
        self.index = 0                        # the closest point reached so far
        self.state, self.reason = "idle", None
        self.revision = 0
        self.out = (0.0, 0.0)
        self.out_time: float | None = None
        self.target: tuple[float, float] | None = None

    # The path ---------------------------------------------------------------

    def set(self, points) -> dict:
        """A new path, as [[x, y], ...] in the map frame. Raises ValueError on one it will not drive."""
        try:
            raw = [(float(p[0]), float(p[1])) for p in points]
        except (TypeError, ValueError, IndexError):
            raise ValueError("a path is a list of [x, y] points in metres") from None
        if any(not math.isfinite(v) for p in raw for v in p):
            raise ValueError("a path is a list of [x, y] points in metres")
        line = resample(raw, self.s.step_m)
        length = (len(line) - 1) * self.s.step_m if line else 0.0
        if length < self.s.min_length_m:
            raise ValueError(f"the path is shorter than {self.s.min_length_m:.1f} m")
        if length > self.s.max_length_m:
            raise ValueError(f"the path is longer than {self.s.max_length_m:.0f} m")
        along = [0.0]
        for a, b in zip(line, line[1:]):
            along.append(along[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        with self.lock:
            self.points, self.along, self.index = line, along, 0
            self.state, self.reason, self.target = "ready", None, None
            self.revision += 1
        return self.status()

    def clear(self) -> dict:
        with self.lock:
            self.points, self.along, self.index = [], [], 0
            self.state, self.reason, self.target = "idle", None, None
            self.revision += 1
        return self.status()

    @property
    def held(self) -> bool:
        return bool(self.points)

    def status(self, points: bool = False) -> dict:
        with self.lock:
            length = self.along[-1] if self.along else 0.0
            done = self.along[self.index] if self.along else 0.0
            answer = {"state": self.state, "reason": self.reason, "revision": self.revision,
                      "length_m": round(length, 2), "done_m": round(done, 2),
                      "target": list(self.target) if self.target else None}
            if points:
                answer["points"] = [[round(x, 3), round(y, 3)] for x, y in self.points]
            return answer

    # Driving ----------------------------------------------------------------

    def release(self) -> None:
        """The finger left: the next hold starts its sticks from rest."""
        with self.lock:
            self.out, self.out_time = (0.0, 0.0), None
            if self.state in ("driving", "stopped"):
                self.state, self.reason = "ready", None

    def sticks(self, speed: float = 1.0) -> dict:
        """One step while the page holds the button: the left stick (lx right, ly forward).
        `speed` is the page's speed slider, 0..1: it scales the stick, but not below
        forward_min and turn_min, or a slow setting would leave the robot standing."""
        now = self.clock()
        pose = self.pose()
        with self.lock:
            wanted = self._wanted(pose, max(0.0, min(1.0, speed)))
            last = self.out_time
            dt = 0.05 if last is None else max(0.0, min(0.2, now - last))
            limit = self.s.slew_per_s * dt
            # Towards zero at once: a stop is never slewed.
            self.out = tuple(w if abs(w) < abs(o) and w * o >= 0.0 else o + max(-limit, min(limit, w - o))
                             for w, o in zip(wanted, self.out))
            self.out_time = now
            return {"lx": self.out[0], "ly": self.out[1], "hold": True}

    def _stop(self, state: str, reason: str | None) -> tuple[float, float]:
        self.state, self.reason = state, reason
        return 0.0, 0.0

    def _wanted(self, pose, speed: float = 1.0) -> tuple[float, float]:
        s = self.s
        if not self.points:
            return self._stop("idle", None)
        if self.state == "done":
            return 0.0, 0.0
        if pose is None or pose.get("age_s") is None or pose["age_s"] > s.pose_max_age_s:
            return self._stop("stopped", "no fresh pose in the map: is the camera's odometry running?")
        if not pose.get("localized", True):
            return self._stop("stopped", "the map has not found the robot yet: drive it around by hand")
        x, y, yaw = pose["x"], pose["y"], pose["yaw"]
        # The closest point, looking only ahead of what was reached: a path that
        # crosses itself is followed in the order it was drawn.
        last = len(self.points) - 1
        best, best_d = self.index, math.inf
        reach = self.along[self.index] + 1.0
        i = self.index
        while i <= last and self.along[i] <= reach:
            d = math.hypot(self.points[i][0] - x, self.points[i][1] - y)
            if d < best_d:
                best, best_d = i, d
            i += 1
        if best_d > s.off_path_m:
            return self._stop("stopped", f"the robot is {best_d:.1f} m from the path: draw a new one from where it is")
        self.index = best
        remaining = self.along[last] - self.along[best]
        end = self.points[last]
        if remaining <= s.goal_m or (remaining < s.lookahead_m
                                     and math.hypot(end[0] - x, end[1] - y) <= s.goal_m):
            self.index = last
            self.target = None
            return self._stop("done", None)
        ahead = best
        while ahead < last and self.along[ahead] - self.along[best] < s.lookahead_m:
            ahead += 1
        tx, ty = self.points[ahead]
        self.target = (tx, ty)
        error = wrap(math.atan2(ty - y, tx - x) - yaw)
        self.state, self.reason = "driving", None
        turn = speed * max(-s.turn_max, min(s.turn_max, s.turn_per_rad * error))
        if abs(error) > s.spot_rad:
            # On the spot, and decidedly.
            turn = math.copysign(max(abs(turn), s.turn_min), error)
            return -turn, 0.0
        if abs(error) < s.aligned_rad:
            turn = 0.0
        forward = speed * s.forward * (1.0 - abs(error) / s.spot_rad)
        forward *= min(1.0, remaining / s.slow_end_m) if s.slow_end_m > 0.0 else 1.0
        return -turn, max(forward, s.forward_min)   # lx right is a right turn: yaw negative
