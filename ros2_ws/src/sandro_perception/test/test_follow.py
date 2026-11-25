"""follow.py on rendered depth: a pair of legs walking in front of the standing robot."""

import math

import numpy as np

from sandro_perception.follow import Follower
from sandro_perception.height_profile import HeightProfile
from test_height_profile import CX, CY, FX, FY, STAND, Robot, render


def legs(x, y):
    """Two posts taller than the camera, 20 cm apart."""
    return [(x - 0.06, x + 0.06, y - 0.16, y - 0.04, 1.0), (x - 0.06, x + 0.06, y + 0.04, y + 0.16, 1.0)]


def watch(where, seconds, robot=None, profile=None, follower=None, t0=0.0, extra=()):
    """The robot standing, `where(t)` -> (x, y) of the legs or None; returns the pieces and the time."""
    robot, profile, follower = robot or Robot(), profile or HeightProfile(), follower or Follower()
    t = t0
    for step in range(int(seconds * 15)):
        t = t0 + step / 15.0
        place = where(t)
        robot.boxes = list(extra) + (legs(*place) if place else [])
        origin, r, roll = robot.pose()
        profile.update_state(t, STAND, (0.0, 0.0), robot.quaternion(roll), 0.0)
        profile.add_depth(t, render(origin, r, profile.s.mount, robot.boxes), FX, FY, CX, CY)
        points, _, _ = profile._fit_input
        follower.update(t, points, float(np.mean(profile.floor)), profile.x, profile.y, profile.yaw)
    return robot, profile, follower, t + 1 / 15.0


def test_legs_in_front_are_taken_and_followed_as_they_walk_off():
    # Standing 0.9 m ahead for a second, then walking away and to the left at 0.3 m/s.
    walk = lambda t: (0.9 + 0.2 * max(0.0, t - 1.0), 0.3 * max(0.0, t - 1.0))
    robot, profile, follower, t = watch(walk, 1.0)
    distance, bearing, away, age = follower.target(t, profile.x, profile.y, profile.yaw)
    # The camera sees the posts' near faces. Standing: no speed.
    assert abs(distance - 0.84) < 0.08 and abs(bearing) < 0.08 and abs(away) < 0.05 and age < 0.1
    robot, profile, follower, t = watch(walk, 2.0, robot, profile, follower, t0=1.0)
    x, y = walk(t)
    distance, bearing, away, age = follower.target(t, profile.x, profile.y, profile.yaw)
    assert abs(distance - math.hypot(x - 0.06, y)) < 0.12 and abs(bearing - math.atan2(y, x - 0.06)) < 0.12
    # It walks off at 0.36 m/s, nearly along the line from the robot.
    assert 0.2 < away < 0.45 and age < 0.1
    # Gone: it is still reported where it was last seen, with how long ago, for search_s.
    robot, profile, follower, t = watch(lambda t: None, 1.5, robot, profile, follower, t0=t)
    last = follower.target(t, profile.x, profile.y, profile.yaw)
    assert last is not None and 1.3 < last[3] < 1.7 and last[2] == 0.0 and abs(last[0] - distance) < 0.25
    robot, profile, follower, t = watch(lambda t: None, 2.0, robot, profile, follower, t0=t)
    assert follower.target(t, profile.x, profile.y, profile.yaw) is None


def test_walking_towards_the_robot_reads_a_negative_speed_and_a_fast_walker_is_kept():
    # From 1.5 m to 0.6 m at 0.6 m/s.
    approach = lambda t: (max(0.6, 1.5 - 0.6 * t), 0.0)
    _, profile, follower, t = watch(approach, 1.0)
    distance, bearing, away, age = follower.target(t, profile.x, profile.y, profile.yaw)
    assert abs(distance - (approach(t)[0] - 0.06)) < 0.12 and -0.75 < away < -0.35 and age < 0.1
    # Walking away at 1 m/s (7 cm per image) it is kept to the edge of the map's window.
    away_fast = lambda t: (0.6 + 1.0 * t, 0.0)
    _, profile, follower, t = watch(away_fast, 0.9)
    distance, _, away, age = follower.target(t, profile.x, profile.y, profile.yaw)
    assert abs(distance - (away_fast(t)[0] - 0.06)) < 0.2 and away > 0.6 and age < 0.1


def test_a_target_lost_from_view_is_found_again_where_it_comes_back():
    """Behind a pillar for a second, then out again 0.3 m further on: the search widens with
    the time unseen, so it is the same target, not a new one from the gate (it stands
    outside the gate)."""
    def walk(t):
        if t < 1.0:
            return 1.0, 0.45 * t
        return None if t < 2.0 else (1.0, 0.75)
    _, profile, follower, t = watch(walk, 1.0)
    assert follower.target(t, profile.x, profile.y, profile.yaw)[3] < 0.1
    _, profile, follower, t = watch(walk, 1.6, None, profile, follower, t0=1.0)
    distance, bearing, _, age = follower.target(t, profile.x, profile.y, profile.yaw)
    assert age < 0.1 and abs(bearing - math.atan2(0.75, 0.94)) < 0.15


def test_a_wall_and_things_beside_the_gate_are_not_taken():
    wall = [(1.0, 1.1, -2.0, 2.0, 1.0)]
    _, profile, follower, t = watch(lambda t: None, 1.0, extra=wall)
    assert follower.target(t, profile.x, profile.y, profile.yaw) is None
    # Legs 0.7 m to the side: seen, but nobody asked the robot to follow them.
    _, profile, follower, t = watch(lambda t: (1.0, 0.7), 1.0)
    assert follower.target(t, profile.x, profile.y, profile.yaw) is None
    # Nothing but floor.
    _, profile, follower, t = watch(lambda t: None, 1.0)
    assert follower.target(t, profile.x, profile.y, profile.yaw) is None


def test_the_target_is_kept_past_something_else_standing_near_the_way():
    # A post 0.5 m to the right of the path the legs walk straight away along.
    post = [(1.2, 1.3, -0.6, -0.5, 1.0)]
    walk = lambda t: (0.8 + 0.25 * t, 0.0)
    _, profile, follower, t = watch(walk, 3.0, extra=post)
    x, y = walk(t)
    distance, bearing, away, age = follower.target(t, profile.x, profile.y, profile.yaw)
    assert abs(distance - (x - 0.06)) < 0.12 and abs(bearing) < 0.1 and 0.1 < away < 0.4 and age < 0.1
