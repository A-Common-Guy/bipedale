"""Drive assist: what joy_teleop does to the driver's command for the obstacles ahead.

Plain Python, no ROS. The input is sandro_perception's /clear_fan: how far the robot's
track is free along its heading and along a fan of headings to either side, from the
map of what the depth camera has seen. Three modes, chosen while driving:

    off    the command goes out as the sticks give it.
    slow   the forward speed is limited so that the robot can stop `stop_m` short of
           the nearest obstacle in its track at `decel_m_s2`: it slows down as it
           closes in and stands still in front of it. Turning and reversing stay free.
    avoid  as slow, and while the driver pushes forward towards an obstacle nearer than
           `avoid_within_m`, a yaw rate is added towards the heading with the most
           room, the nearer to straight on the better. Blocked, the robot turns on the
           spot until its track is free and drives on: hold the stick forward and it
           finds its way around a box. Where no heading is better than straight on
           (a wall across the way) it only stops.

An aid for the driver, not a safety function: the camera sees 87 degrees ahead from
0.35 m, nothing behind or beside the robot, nothing thinner than a few centimetres and
nothing above 0.45 m; the map is 0.2 s old. Without fresh data (no camera, or the fan
older than `timeout_s`) the command goes out untouched and `state` says so. Reversing is
never limited: nothing looks that way.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

MODES = ("off", "slow", "avoid")


@dataclass
class Settings:
    stop_m: float = 0.30            # stand still this far from an obstacle (from the wheels' contact line)
    decel_m_s2: float = 0.5         # the braking the speed limit allows for
    clear_max_m: float = 2.0        # the fan's reading when nothing is in the way
    timeout_s: float = 0.6          # a fan older than this is no data
    avoid_within_m: float = 1.2     # steer only for an obstacle nearer than this
    gain_m: float = 0.25            # a heading must offer this much more room than straight on
    turn_cost_m_rad: float = 0.5    # room a heading must offer per radian it lies off straight on
    steer_gain_per_s: float = 2.0   # yaw rate per radian to the chosen heading
    steer_max_rad_s: float = 1.0    # the most yaw rate the assist adds
    keep_side_m: float = 0.3        # the other side must be this much better to change sides


@dataclass
class State:
    mode: str = "off"
    data: bool = False              # the fan is fresh
    clear_m: float | None = None    # free straight ahead
    limit_m_s: float | None = None  # the forward speed limit, None when there is none
    limiting: bool = False          # the driver asked for more than the limit
    steer_rad: float = 0.0          # the heading steered towards, to the left of the robot's
    yaw_rad_s: float = 0.0          # the yaw rate added


def speed_limit(clear_m: float, s: Settings) -> float | None:
    """The forward speed from which the robot still stops stop_m short of an obstacle
    clear_m ahead; None when nothing is in the way."""
    if clear_m >= s.clear_max_m - 1e-3:
        return None
    return math.sqrt(2.0 * s.decel_m_s2 * max(0.0, clear_m - s.stop_m))


def best_heading(fan: list[tuple[float, float]], previous_rad: float, s: Settings) -> float:
    """The heading of `fan` ((rad to the left, m free) pairs) worth turning to, or 0.0 when
    none beats straight on by gain_m after its turn cost. The side steered to before
    (previous_rad) is kept unless the other one is keep_side_m better."""
    ahead = min((pair for pair in fan), key=lambda pair: abs(pair[0]))[1]
    best, best_score = 0.0, ahead + s.gain_m
    for angle, clear in fan:
        if abs(angle) < 1e-6:
            continue
        score = clear - s.turn_cost_m_rad * abs(angle)
        if previous_rad and angle * previous_rad > 0.0:
            score += s.keep_side_m
        if score > best_score:
            best, best_score = angle, score
    return best


def apply(mode: str, forward: float, yaw: float, fan: list[tuple[float, float]] | None,
          age_s: float | None, yaw_limit: float, previous: State | None = None,
          s: Settings | None = None) -> tuple[float, float, State]:
    """(forward, yaw, state) for the driver's (forward m/s, yaw rad/s). fan: /clear_fan as
    (rad, m) pairs, age_s: how old it is; yaw_limit: the running controller's yaw limit."""
    s = s or Settings()
    state = State(mode=mode if mode in MODES else "off")
    if state.mode == "off":
        return forward, yaw, state
    if not fan or age_s is None or age_s > s.timeout_s:
        return forward, yaw, state
    state.data = True
    # The fan is age_s old and the robot has driven on since.
    ahead = min(fan, key=lambda pair: abs(pair[0]))[1]
    travelled = max(0.0, forward) * age_s if ahead < s.clear_max_m - 1e-3 else 0.0
    state.clear_m = max(0.0, ahead - travelled)
    state.limit_m_s = speed_limit(state.clear_m, s)
    if forward <= 0.0:
        return forward, yaw, state
    out = forward
    if state.limit_m_s is not None and forward > state.limit_m_s:
        out, state.limiting = state.limit_m_s, True
    if state.mode == "avoid" and state.clear_m < s.avoid_within_m:
        state.steer_rad = best_heading(fan, previous.steer_rad if previous else 0.0, s)
        if state.steer_rad:
            state.yaw_rad_s = max(-s.steer_max_rad_s, min(s.steer_max_rad_s, s.steer_gain_per_s * state.steer_rad))
            yaw = max(-yaw_limit, min(yaw_limit, yaw + state.yaw_rad_s)) if yaw_limit > 0.0 else yaw + state.yaw_rad_s
    return out, yaw, state


def fan_pairs(data) -> list[tuple[float, float]] | None:
    """/clear_fan's data as (rad, m) pairs; None when it is not that."""
    values = [float(v) for v in data]
    if len(values) < 2 or len(values) % 2 or not all(math.isfinite(v) for v in values):
        return None
    return list(zip(values[0::2], values[1::2]))
