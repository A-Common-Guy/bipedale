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
    distance, bearing = follower.target(t, profile.x, profile.y, profile.yaw)
    # The camera sees the posts' near faces.
    assert abs(distance - 0.84) < 0.08 and abs(bearing) < 0.08
    robot, profile, follower, t = watch(walk, 2.0, robot, profile, follower, t0=1.0)
    x, y = walk(t)
    distance, bearing = follower.target(t, profile.x, profile.y, profile.yaw)
    assert abs(distance - math.hypot(x - 0.06, y)) < 0.12 and abs(bearing - math.atan2(y, x - 0.06)) < 0.12
    # Gone: the target is dropped after lost_s, not before.
    robot, profile, follower, t = watch(lambda t: None, 0.5, robot, profile, follower, t0=t)
    assert follower.target(t, profile.x, profile.y, profile.yaw) is not None
    robot, profile, follower, t = watch(lambda t: None, 1.0, robot, profile, follower, t0=t)
    assert follower.target(t, profile.x, profile.y, profile.yaw) is None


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
    distance, bearing = follower.target(t, profile.x, profile.y, profile.yaw)
    assert abs(distance - (x - 0.06)) < 0.12 and abs(bearing) < 0.1
