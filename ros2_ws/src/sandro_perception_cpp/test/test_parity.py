"""The C++ core against sandro_perception's Python one, on the same inputs.

Each scenario drives a recording HeightProfile (and Follower) with sandro_perception's own
rendered-depth harness, the scenes of its tests; the C++ replay tool is then fed the same
state samples and images and asked the same questions at the same moments: the map's slots
(heights, keys, times, candidates), local_map(), clear_fan() in both modes, the pose, the
floor fit, the points kept for the follower and the follower's target.

What is asked for: the same cells, the same keys, the same fans, heights within 1e-5 m.
What comes out on the development image (x86-64, reference BLAS under numpy) is the same
bits everywhere but the floor fit, which numpy solves by SVD and the C++ by the normal
equations (1e-12). SANDRO_PARITY_REPORT=<file> writes every scenario's largest differences
there; `pytest -s` prints them.
"""

import json
import math
import os
import platform
from dataclasses import replace

import numpy as np
import pytest

import perception_trace
from perception_trace import Recorder, compare, run_cpp

try:
    from test_follow import watch
    from test_height_profile import CX, CY, FX, FY, PLANK, STAND, Robot, drive, render
    from sandro_perception.follow import Settings as FollowSettings
    from sandro_perception.height_profile import Mount, Settings
except ImportError:         # the package without sandro_perception beside it
    pytest.skip("sandro_perception's test harness is not beside this package", allow_module_level=True)

if perception_trace.replay_tool() is None:
    pytest.skip("the replay tool is not built", allow_module_level=True)


# Where the two are known to give the same bits (measured: x86-64, numpy on the reference
# BLAS, glibc's libm under both), a difference of any size is a regression. Elsewhere the
# sums under numpy's matmul may be fused or reordered by the BLAS: the tolerances hold.
# SANDRO_PARITY_EXACT=0 / 1 overrides.
EXACT = os.environ.get("SANDRO_PARITY_EXACT", "1" if platform.machine() == "x86_64" else "0") == "1"


# The scenarios: each returns the Recorder it has driven. ------------------------------

def flat_floor():
    rec, robot = Recorder(), Robot()
    t = drive(robot, rec.profile, 1.0)
    drive(robot, rec.profile, 1.6, speed=0.5, t0=t)
    return rec


def plank():
    """Up to the plank through the blind zone, onto it with the right wheel, and off."""
    rec, robot = Recorder(), Robot([PLANK])
    t = drive(robot, rec.profile, 0.5)
    t = drive(robot, rec.profile, (1.2 - 0.0207) / 0.5, speed=0.5, t0=t)
    t = drive(robot, rec.profile, 0.4 / 0.5, speed=0.5, t0=t)
    drive(robot, rec.profile, 0.5 / 0.5, speed=0.5, t0=t)
    return rec


def box_ahead():
    rec, robot = Recorder(), Robot([(1.2, 1.5, -0.3, 0.3, 0.30)])
    drive(robot, rec.profile, 1.0, speed=0.2, noise=0.002)
    return rec


def box_to_the_right():
    rec, robot = Recorder(), Robot([(1.0, 1.3, -0.5, 0.1, 0.30)])
    drive(robot, rec.profile, 1.0, speed=0.1, noise=0.002)
    return rec


def wall_and_block():
    """A block lower than the camera and a wall taller than it, noisy."""
    rec, robot = Recorder(), Robot([(0.9, 1.0, -1.0, 0.0, 0.15), (1.1, 2.1, 0.0, 1.0, 0.6)])
    drive(robot, rec.profile, 1.5, speed=0.2, noise=0.006)
    return rec


def drop_platform():
    """On a platform that ends 1 m ahead: the floor beyond is 12 cm lower."""
    rec, robot = Recorder(), Robot([(-1.0, 1.0, -2.0, 2.0, 0.12)])
    drive(robot, rec.profile, 1.0, speed=0.1, noise=0.002)
    return rec


def table_edge():
    """On a table 0.8 m high that ends 1 m ahead: the void-floor path."""
    rec, robot = Recorder(), Robot([(-1.0, 1.0, -2.0, 2.0, 0.80)])
    drive(robot, rec.profile, 1.0, speed=0.1, noise=0.002)
    return rec


def table_edge_without_void_floor():
    rec = Recorder(replace(Settings(), void_floor=False))
    drive(Robot([(-1.0, 1.0, -2.0, 2.0, 0.80)]), rec.profile, 1.0, speed=0.1, noise=0.002)
    return rec


def table_edge_driven_up_to():
    """The same table, driven to 0.3 m from the edge on a curve, rocking."""
    rec, robot = Recorder(), Robot([(-3.0, 1.0, -3.0, 3.0, 0.80)])
    t = drive(robot, rec.profile, 1.0, speed=0.3, yaw_rate=0.4, noise=0.002,
              pitch=lambda t: 0.05 * math.sin(6.0 * t))
    drive(robot, rec.profile, 1.0, speed=0.3, yaw_rate=-0.4, noise=0.002, t0=t,
          pitch=lambda t: 0.05 * math.sin(6.0 * t))
    return rec


def rocking_body_late_noisy_images():
    """The body rocks 3 degrees at 1 Hz while driving, the images arrive 60 ms late."""
    rec = Recorder()
    drive(Robot(), rec.profile, 3.0, speed=0.4, pitch=lambda t: math.radians(3.0) * math.sin(2 * math.pi * t),
          delay=0.06, noise=0.002)
    return rec


def turning_and_forgetting():
    rec, robot = Recorder(), Robot([PLANK])
    t = drive(robot, rec.profile, 2.5, speed=0.5)
    drive(robot, rec.profile, 1.6, yaw_rate=1.0, t0=t)
    rec.query()
    # Past the map's memory: the same slots, none of them known. And asked about an earlier time.
    profile = rec.profile
    profile.update_state(profile.time + profile.s.max_age_s + 1.0, STAND, (0.0, 0.0), robot.quaternion(0.0), 0.0)
    rec.query(profile.time - 3.0)
    return rec


def curve_with_pitch():
    rec = Recorder()
    drive(Robot(), rec.profile, 4.0, speed=0.4, yaw_rate=0.5, pitch=lambda t: 0.08 * math.sin(5.0 * t))
    return rec


def backwards_across_the_origin():
    """Negative cell indices, and a window that wraps the other way."""
    rec, robot = Recorder(), Robot([(-2.6, -2.3, -0.3, 0.3, 0.2)])
    robot.yaw = math.pi
    t = drive(robot, rec.profile, 3.0, speed=0.5, noise=0.002)
    drive(robot, rec.profile, 2.0, speed=-0.4, yaw_rate=0.7, noise=0.002, t0=t)
    return rec


def one_bad_image():
    """An image with a thing the next one does not show, then the same thing twice."""
    rec, robot = Recorder(every=1), Robot()
    profile = rec.profile
    t = drive(robot, profile, 0.5)
    t = drive(robot, profile, 1.0, speed=0.5, t0=t)
    origin, r, _ = robot.pose()
    ghost = render(origin, r, profile.s.mount, [(robot.x + 0.3, robot.x + 0.5, -1.0, 1.0, 0.2)])
    profile.add_depth(t - 0.02, ghost, FX, FY, CX, CY)
    t = drive(robot, profile, 0.5, t0=t)
    for _ in range(2):
        profile.add_depth(t - 0.02, ghost, FX, FY, CX, CY)
        t += 0.07
        profile.update_state(t, STAND, (0.0, 0.0), robot.quaternion(0.0), 0.0)
    return rec


def step_with_the_odometry_run_long():
    rec, robot = Recorder(), Robot([(2.0, 4.0, -1.0, 1.0, 0.05)])
    t = drive(robot, rec.profile, 0.5)
    t = drive(robot, rec.profile, (2.0 - 0.077 - 0.0207) / 0.5, speed=0.5, t0=t)
    rec.shift(0.08)
    for _ in range(10):
        t += 0.02
        rec.profile.update_state(t, STAND, (0.0, 0.0), robot.quaternion(0.0), 0.0)
    rec.query()
    drive(robot, rec.profile, 1.0, speed=0.5, t0=t + 0.02)
    return rec


def images_as_16_bit_millimetres():
    """As the node passes a D435's images: uint16, scale 0.001."""
    rec, robot = Recorder(uint16=True), Robot([PLANK, (1.9, 2.2, -0.3, 0.3, 0.30)])
    drive(robot, rec.profile, 2.0, speed=0.4, noise=0.004, pitch=lambda t: 0.04 * math.sin(7.0 * t))
    return rec


def images_with_holes_and_far_points():
    """Pixels without depth, nan and inf (a float image is not cleaned by the core)."""
    rec, robot = Recorder(every=1), Robot([(1.2, 1.5, -0.3, 0.3, 0.30)])
    profile, rng = rec.profile, np.random.default_rng(3)
    for step in range(12):
        t = step / 15.0
        origin, r, roll = robot.pose()
        profile.update_state(t, STAND, (0.0, 0.0), robot.quaternion(roll), 0.0)
        image = render(origin, r, profile.s.mount, robot.boxes, 0.003, rng)
        holes = rng.random(image.shape)
        image[holes < 0.05] = 0.0
        image[(holes > 0.05) & (holes < 0.06)] = np.nan
        image[(holes > 0.06) & (holes < 0.07)] = np.inf
        image[(holes > 0.07) & (holes < 0.08)] = 7.5
        profile.add_depth(t, image, FX, FY, CX, CY)
    return rec


def another_mount_and_other_settings():
    """A camera rolled and yawed on its mount, and none of the default numbers."""
    mount = Mount(x_m=0.10, y_m=-0.02, z_m=0.03, pitch_rad=0.30, roll_rad=0.03, yaw_rad=-0.05)
    settings = replace(Settings(), mount=mount, cell_m=0.05, stride=3, min_range_m=0.3, max_range_m=2.2,
                       min_points=4, blend=0.45, spread=1.2, confirm_m=0.025, max_age_s=5.0, step_m=0.04,
                       gap_m=0.47, slope=0.2, drop_m=0.06, corridor_margin_m=0.11, footprint_m=0.07,
                       window_ahead_m=0.7)
    rec = Recorder(settings, clear_max=1.7)
    robot = Robot([PLANK, (1.6, 1.9, 0.0, 0.5, 0.2), (2.6, 9.0, -3.0, 3.0, -0.2)])
    t = drive(robot, rec.profile, 2.0, speed=0.5, noise=0.003, delay=0.04,
              true_mount=replace(mount, pitch_rad=0.32))
    drive(robot, rec.profile, 1.5, yaw_rate=0.8, noise=0.003, t0=t)
    return rec


def level_camera():
    rec = Recorder(replace(Settings(), mount=Mount(pitch_rad=0.0)))
    drive(Robot(), rec.profile, 1.0)
    return rec


def legs_walking_off_and_gone():
    """The follower: legs standing, walking away to the left, gone, dropped."""
    rec = Recorder()
    walk = lambda t: (0.9 + 0.2 * max(0.0, t - 1.0), 0.3 * max(0.0, t - 1.0))
    robot, profile, follower, t = watch(walk, 1.0, profile=rec.profile, follower=rec.follower)
    robot, profile, follower, t = watch(walk, 2.0, robot, profile, follower, t0=1.0)
    robot, profile, follower, t = watch(lambda t: None, 1.5, robot, profile, follower, t0=t)
    watch(lambda t: None, 2.0, robot, profile, follower, t0=t)
    return rec


def legs_approaching_then_fast_away():
    rec = Recorder()
    robot, profile, follower, t = watch(lambda t: (max(0.6, 1.5 - 0.6 * t), 0.0), 1.0, profile=rec.profile,
                                        follower=rec.follower)
    watch(lambda t: (0.6 + 1.0 * (t - 1.0), 0.0), 0.9, robot, profile, follower, t0=t)
    return rec


def legs_lost_behind_a_pillar_and_found():
    def walk(t):
        if t < 1.0:
            return 1.0, 0.45 * t
        return None if t < 2.0 else (1.0, 0.75)
    rec = Recorder()
    _, profile, follower, _ = watch(walk, 1.0, profile=rec.profile, follower=rec.follower)
    watch(walk, 1.6, None, profile, follower, t0=1.0)
    return rec


def wall_and_legs_beside_the_gate():
    rec = Recorder()
    watch(lambda t: None, 1.0, profile=rec.profile, follower=rec.follower, extra=[(1.0, 1.1, -2.0, 2.0, 1.0)])
    watch(lambda t: (1.0, 0.7), 1.0, None, rec.profile, rec.follower, t0=1.0)
    return rec


def legs_past_a_post_and_against_a_wall():
    """Walking away past a post, up to a wall: the merged points keep the target's place."""
    rec = Recorder(follow=FollowSettings(gate_far_m=1.4, gate_half_m=0.3, max_width_m=0.6, search_s=2.0))
    extra = [(1.2, 1.3, -0.6, -0.5, 1.0), (1.75, 1.85, -2.0, 2.0, 1.0)]
    watch(lambda t: (min(0.8 + 0.25 * t, 1.66), 0.0), 4.5, profile=rec.profile, follower=rec.follower, extra=extra)
    return rec


def legs_followed_by_a_turning_robot():
    """The robot turns and drives while the legs walk a curve: the bearing wraps with the yaw."""
    rec, robot = Recorder(), Robot()
    profile, follower = rec.profile, rec.follower
    rng = np.random.default_rng(5)
    for step in range(60):
        t = step / 15.0
        angle = 0.5 * t
        place = (robot.x + 1.0 * math.cos(angle), robot.y + 1.0 * math.sin(angle))
        robot.boxes = [(place[0] - 0.06, place[0] + 0.06, place[1] - 0.16, place[1] - 0.04, 1.0),
                       (place[0] - 0.06, place[0] + 0.06, place[1] + 0.04, place[1] + 0.16, 1.0)]
        robot.yaw = angle - 0.1
        robot.x += 0.01 * math.cos(robot.yaw)
        robot.y += 0.01 * math.sin(robot.yaw)
        origin, r, roll = robot.pose()
        wheel = 0.15 / robot.body.wheel_radius_m
        profile.update_state(t, STAND, (wheel, wheel), robot.quaternion(roll), 0.0, 0.5)
        images = profile.images
        profile.add_depth(t, render(origin, r, profile.s.mount, robot.boxes, 0.002, rng), FX, FY, CX, CY)
        if profile.images != images:            # as the node does
            follower.update(t, profile.last_points, float(np.mean(profile.floor)), profile.x, profile.y, profile.yaw)
    return rec


SCENARIOS = [flat_floor, plank, box_ahead, box_to_the_right, wall_and_block, drop_platform, table_edge,
             table_edge_without_void_floor, table_edge_driven_up_to, rocking_body_late_noisy_images,
             turning_and_forgetting, curve_with_pitch, backwards_across_the_origin, one_bad_image,
             step_with_the_odometry_run_long, images_as_16_bit_millimetres, images_with_holes_and_far_points,
             another_mount_and_other_settings, level_camera, legs_walking_off_and_gone,
             legs_approaching_then_fast_away, legs_lost_behind_a_pillar_and_found,
             wall_and_legs_beside_the_gate, legs_past_a_post_and_against_a_wall,
             legs_followed_by_a_turning_robot]

# What a scenario must have shown for it to mean anything: (key of the last query, a test of it).
SHOWS = {
    "box_ahead": lambda q: (q["cells"] == 100).sum() >= 10 and q["fan"][4] < 1.3,
    "drop_platform": lambda q: (q["cells"] == 90).sum() >= 10 and q["drops"][4] < 1.2,
    "table_edge": lambda q: (q["cells"] == 90).sum() >= 5 and q["drops"][4] < 1.2,
    "table_edge_without_void_floor": lambda q: q["fan"][4] == 2.0,
    "plank": lambda q: (q["cells"] >= 90).sum() == 0 and (q["cells"] == 0).sum() > 300,
    "level_camera": lambda q: np.isfinite(q["fit"]).all(),
}


@pytest.mark.parametrize("scenario", SCENARIOS, ids=lambda f: f.__name__)
def test_the_cpp_core_answers_as_the_python_one(scenario, tmp_path):
    rec = scenario()
    rec.query()
    got, _ = run_cpp(rec, tmp_path, scenario.__name__)
    report = compare(rec.expected, got, rec.profile.s.max_age_s)
    print(f"\n{scenario.__name__}: {json.dumps(report)}")
    path = os.environ.get("SANDRO_PARITY_REPORT")
    if path:
        with open(path, "a", encoding="utf-8") as stream:
            stream.write(json.dumps({"scenario": scenario.__name__, **report}) + "\n")
    assert report["order"] and len(got) == len(rec.expected)
    assert report["queries"] >= 2 and report["images"] >= 10
    last = rec.expected[-1][1]
    assert SHOWS.get(scenario.__name__, lambda q: True)(last), "the scenario does not show what it is for"
    if scenario.__name__.startswith("legs") or scenario.__name__.startswith("wall_and_legs"):
        assert report["targets"] >= 10
    # The same decisions everywhere: which floor cell a slot holds, whether it is known,
    # how many cells an image refreshed, obstacle or drop or free, how far the track is clear.
    for key in ("keys_differ", "known_differ", "refreshed_differs", "cells_differ", "points_count_differs",
                "target_presence_differs"):
        assert report[key] == 0, (key, report)
    assert report["fan_m"] == 0.0 and report["drops_m"] == 0.0 and report["corner_m"] == 0.0, report
    # And the same numbers: the map's heights (float32, m), the points, the pose, the target.
    assert report["height_m"] <= 1e-5 and report["candidate_m"] <= 1e-5 and report["seen_s"] == 0.0, report
    assert report["points_m"] <= 1e-9 and report["pose"] <= 1e-9 and report["target"] <= 1e-9, report
    if EXACT:
        for key in ("height_m", "candidate_m", "points_m", "pose", "target"):
            assert report[key] == 0.0, (key, report)
    # The floor fit: numpy's SVD against the normal equations.
    assert report["fit"] <= 1e-7, report


def test_the_follower_scenarios_find_and_lose_a_target():
    """The traces above are worth something only if the target is there, moves and is dropped."""
    rec = legs_walking_off_and_gone()
    seen = [e[1] for e in rec.expected if e[0] == "T"]
    assert seen[20][0] == 1.0 and abs(seen[20][1] - 0.84) < 0.15        # range, standing
    assert max(v[3] for v in seen) > 0.2 and seen[-1][0] == 0.0         # walked off; dropped
    rec = legs_past_a_post_and_against_a_wall()
    assert sum(e[1][0] for e in rec.expected if e[0] == "T") > 40
