"""Drive assist: what joy_teleop does to the driver's command for the obstacles ahead.

Plain Python, no ROS. The input is sandro_perception's /drive_hints, from the map of
what the depth camera has seen: how far the robot's track is free along its heading and
along a fan of headings to either side, how far the nearest edge of a drop is, and where
the thing to follow stands. Three modes, chosen while driving:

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

Beside the mode, two things of their own:

    cliff guard  (`cliff`) the forward speed is limited so that the robot stops
           `cliff_stop_m` short of the edge of a drop in its track: a stair down, a
           kerb, a table's edge. In every mode, off too; a drop is worse than a bump, so
           its distance is its own and larger.
    follow       while the driver holds the follow button with the deadman, the robot
           drives after the thing the camera tracks (what stood in front of it: a
           person's legs) and keeps `follow_distance_m` to it, turning to face it. It
           keeps pace: the speed at which the target walks away is added to the command,
           so it does not lag behind a walker. Walk towards it and it backs away, as
           fast as `follow_back_m_s`, held `back_stop_m` short of what the map still
           remembers behind the robot; where the map knows nothing it backs blind.
           Lost from view, the robot turns to where the target was last seen and
           waits there until it is dropped. The sticks are ignored meanwhile; the
           speed limits above hold, and steering around obstacles is off (the thing
           followed is one). No target: it stands. With `follow_me_only` it
           also stands unless the Pi camera's recognition (deploy/pi/who) has seen
           the person enrolled within `follow_me_seen_s`: what the depth camera
           tracks is then followed only while "me" is in view, and a stranger who
           steps in front when I am gone is not. It only ever takes motion away.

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
    cliff_stop_m: float = 0.5       # the cliff guard: stand still this far from the edge of a drop
    follow_distance_m: float = 0.8  # follow: the distance kept to the target
    follow_gain_per_s: float = 1.2  # forward speed per metre of distance error
    follow_pace: float = 0.9        # share of the target's own speed added to the command
    follow_speed_m_s: float = 0.8   # the most forward speed while following (and never above the controller's own)
    follow_back_m_s: float = 0.35   # the most it backs away from a target that comes closer
    follow_deadband_m: float = 0.06 # no motion for a distance error within this, the target standing
    follow_yaw_gain_per_s: float = 2.5   # yaw rate per radian of bearing
    follow_yaw_rad_s: float = 1.5   # the most yaw rate while following
    follow_seen_s: float = 0.4      # a target unseen for longer is only turned to, not driven after
    back_stop_m: float = 0.25       # backing away: stand still this far from what the map remembers behind
    follow_me_only: float = 0.0     # 1: follow only while the recognition sees "me" (0: whoever stands there)
    follow_me_seen_s: float = 2.0   # "me" unseen for longer: stand


@dataclass
class State:
    mode: str = "off"
    data: bool = False              # the fan is fresh
    clear_m: float | None = None    # free straight ahead
    limit_m_s: float | None = None  # the forward speed limit, None when there is none
    limiting: bool = False          # the driver asked for more than the limit
    steer_rad: float = 0.0          # the heading steered towards, to the left of the robot's
    yaw_rad_s: float = 0.0          # the yaw rate added
    cliff: bool = False             # the cliff guard is on
    drop_m: float | None = None     # the nearest edge of a drop in the track, None when there is none
    cliff_limiting: bool = False    # the cliff guard is what holds the speed down
    following: bool = False         # the follow button is held
    target: tuple | None = None     # (range m, bearing rad, speed away m/s, age s) of the thing followed
    searching: bool = False         # following, the target out of view: turning to where it was
    back_m: float | None = None     # free straight back, where the map remembers something
    unknown: bool = False           # following, follow_me_only: "me" is not in the camera's view, standing


@dataclass
class Hints:
    """/drive_hints, decoded."""
    fan: list                       # [(rad to the left, m free), ...]
    drop_m: float                   # m to the nearest edge of a drop in the track (clear_max_m: none)
    target: tuple | None            # (range m, bearing rad, speed away m/s, age s) of the thing to follow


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
        if abs(angle) < 1e-6 or abs(angle) > math.pi / 2.0:       # not straight on, and not backwards
            continue
        score = clear - s.turn_cost_m_rad * abs(angle)
        if previous_rad and angle * previous_rad > 0.0:
            score += s.keep_side_m
        if score > best_score:
            best, best_score = angle, score
    return best


def follow_command(target: tuple | None, s: Settings) -> tuple[float, float]:
    """(forward m/s, yaw rad/s) that keeps follow_distance_m to the target and faces it;
    standing still without one. target: (range m, bearing rad[, speed away m/s, age s])."""
    if target is None:
        return 0.0, 0.0
    distance, bearing = target[0], target[1]
    away, age = (target[2], target[3]) if len(target) >= 4 else (0.0, 0.0)
    yaw = max(-s.follow_yaw_rad_s, min(s.follow_yaw_rad_s, s.follow_yaw_gain_per_s * bearing))
    if age > s.follow_seen_s:
        # Out of view: turn to where it was last seen, and wait there.
        return 0.0, yaw
    error = distance - s.follow_distance_m
    standing = abs(away) < 0.1
    forward = 0.0 if standing and abs(error) < s.follow_deadband_m else s.follow_gain_per_s * error
    # Keep its pace: a walker is followed at the walker's speed, not at the distance error's.
    # (A standing target's speed is the tracker's noise: it would make the robot hunt.)
    if not standing:
        forward += s.follow_pace * away
    # Facing away from it, turn first: driving on would lose it from the camera's view.
    if forward > 0.0:
        forward *= math.cos(abs(bearing) * 2.0) if abs(bearing) < math.pi / 4.0 else 0.0
    forward = max(-s.follow_back_m_s, min(s.follow_speed_m_s, forward))
    return forward, yaw


def apply(mode: str, forward: float, yaw: float, hints: Hints | list | None,
          age_s: float | None, yaw_limit: float, previous: State | None = None,
          s: Settings | None = None, cliff: bool = False, follow: bool = False,
          forward_limit: float = 0.0, me_age_s: float | None = None) -> tuple[float, float, State]:
    """(forward, yaw, state) for the driver's (forward m/s, yaw rad/s). hints: /drive_hints
    (or only its fan, as (rad, m) pairs), age_s: how old it is; yaw_limit: the running
    controller's yaw limit; cliff: the cliff guard is on; follow: the follow button is held;
    forward_limit: the running controller's speed limit, which follow keeps to (0: unknown);
    me_age_s: how long ago the recognition last saw the person enrolled (None: never)."""
    s = s or Settings()
    if hints is not None and not isinstance(hints, Hints):
        hints = Hints(fan=list(hints), drop_m=s.clear_max_m, target=None) if hints else None
    state = State(mode=mode if mode in MODES else "off", cliff=cliff, following=follow)
    fresh = hints is not None and bool(hints.fan) and age_s is not None and age_s <= s.timeout_s
    if follow:
        # Without the camera there is nothing to follow: the robot stands.
        state.target = hints.target if fresh else None
        forward, yaw = follow_command(state.target, s)
        if forward_limit > 0.0:
            forward = max(-forward_limit, min(forward_limit, forward))
        if yaw_limit > 0.0:
            yaw = max(-yaw_limit, min(yaw_limit, yaw))
        state.searching = state.target is not None and len(state.target) >= 4 and state.target[3] > s.follow_seen_s
        if s.follow_me_only and (me_age_s is None or me_age_s > s.follow_me_seen_s):
            forward, yaw, state.unknown, state.searching = 0.0, 0.0, True, False
        if fresh and forward < 0.0:
            # Backing away: held short of what the map remembers behind the robot. Where it
            # remembers nothing the fan reads free, and the robot backs blind.
            behind = [clear for angle, clear in hints.fan if abs(abs(angle) - math.pi) < 0.2]
            if behind and behind[0] < s.clear_max_m - 1e-3:
                state.back_m = behind[0]
                limit = math.sqrt(2.0 * s.decel_m_s2 * max(0.0, behind[0] - s.back_stop_m))
                if -forward > limit:
                    forward, state.limiting = -limit, True
    if not fresh or (state.mode == "off" and not cliff and not follow):
        return forward, yaw, state
    state.data = True
    fan = hints.fan
    # The hints are age_s old and the robot has driven on since.
    travelled = max(0.0, forward) * age_s
    limits = []
    if state.mode != "off" or follow:
        ahead = min(fan, key=lambda pair: abs(pair[0]))[1]
        state.clear_m = max(0.0, ahead - (travelled if ahead < s.clear_max_m - 1e-3 else 0.0))
        state.limit_m_s = speed_limit(state.clear_m, s)
        if state.limit_m_s is not None:
            limits.append((state.limit_m_s, False))
    if cliff and hints.drop_m < s.clear_max_m - 1e-3:
        state.drop_m = max(0.0, hints.drop_m - travelled)
        limits.append((math.sqrt(2.0 * s.decel_m_s2 * max(0.0, state.drop_m - s.cliff_stop_m)), True))
    if forward <= 0.0:
        return forward, yaw, state
    out = forward
    if limits:
        limit, by_cliff = min(limits)
        state.limit_m_s = limit
        if forward > limit:
            out, state.limiting, state.cliff_limiting = limit, True, by_cliff
    if state.mode == "avoid" and not follow and state.clear_m is not None and state.clear_m < s.avoid_within_m:
        state.steer_rad = best_heading(fan, previous.steer_rad if previous else 0.0, s)
        if state.steer_rad:
            state.yaw_rad_s = max(-s.steer_max_rad_s, min(s.steer_max_rad_s, s.steer_gain_per_s * state.steer_rad))
            yaw = max(-yaw_limit, min(yaw_limit, yaw + state.yaw_rad_s)) if yaw_limit > 0.0 else yaw + state.yaw_rad_s
    return out, yaw, state


def hints(data) -> Hints | None:
    """/drive_hints' data ([drop m; the target's range m, bearing rad, speed away m/s and
    age s; then (rad, m) pairs]); None when it is not that."""
    values = [float(v) for v in data]
    if len(values) < 7 or len(values) % 2 == 0 or not math.isfinite(values[0]):
        return None
    fan = fan_pairs(values[5:])
    if fan is None:
        return None
    target = tuple(values[1:5]) if all(math.isfinite(v) for v in values[1:5]) else None
    return Hints(fan=fan, drop_m=values[0], target=target)


def fan_pairs(data) -> list[tuple[float, float]] | None:
    """A fan's values as (rad, m) pairs; None when they are not that."""
    values = [float(v) for v in data]
    if len(values) < 2 or len(values) % 2 or not all(math.isfinite(v) for v in values):
        return None
    return list(zip(values[0::2], values[1::2]))
