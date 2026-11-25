"""height_profile.py against rendered depth: a pinhole camera on the robot's mount looking at
a floor with boxes, the robot driven over it kinematically."""

import math

import numpy as np
import pytest

from sandro_perception.height_profile import (Body, HeightProfile, Mount, Settings, axles,
                                              optical_to_body, rotation)

W, H, FX, FY, CX, CY = 424, 240, 215.0, 215.0, 212.0, 120.0     # a D435 at 424 x 240
STAND = {"right_motor_inner": 0.4113, "right_motor_outer": 0.2171,
         "left_motor_inner": 0.2152, "left_motor_outer": 0.4129}
PLANK = (1.5, 1.7, -0.5, 0.0, 0.03)      # x0, x1, y0, y1, height: under the right track only


def floor_height(x, y, boxes):
    return max([h for x0, x1, y0, y1, h in boxes if x0 <= x <= x1 and y0 <= y <= y1], default=0.0)


def render(origin, r_body, mount: Mount, boxes, noise=0.0, rng=None):
    """Depth along the view (m) of a floor at z = 0 with boxes on it; 0 beyond 6 m."""
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - CX) / FX, (v - CY) / FY, np.ones((H, W))], -1) @ (r_body @ optical_to_body(mount)).T
    eye = origin + r_body @ np.array([mount.x_m, mount.y_m, mount.z_m])
    depth = np.full((H, W), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -eye[2] / rays[..., 2]
        depth = np.where((rays[..., 2] < 0) & (t > 0), t, depth)
        for x0, x1, y0, y1, h in boxes:
            lo, hi = np.array([x0, y0, -1.0]), np.array([x1, y1, h])
            t0, t1 = (lo - eye) / rays, (hi - eye) / rays
            near, far = np.minimum(t0, t1).max(-1), np.maximum(t0, t1).min(-1)
            depth = np.where((near < far) & (near > 0) & (near < depth), near, depth)
    depth = np.where(depth < 6.0, depth, 0.0)
    if noise:
        depth = np.where(depth > 0, depth + rng.normal(0.0, noise, depth.shape) * depth ** 2, 0.0)
    return depth.astype(np.float32)


class Robot:
    """The true robot: where it is, and the pose its wheels on the floor give its body."""

    def __init__(self, boxes=(), body=Body()):
        self.boxes, self.body = list(boxes), body
        self.x = self.y = self.yaw = 0.0
        self.pitch = 0.0
        self.axles = axles(STAND, body)

    def pose(self):
        wheels = np.array([[self.x, self.y]] * 2) + np.outer(self.axles[:, 1], [-math.sin(self.yaw), math.cos(self.yaw)])
        floor = np.array([floor_height(*w, self.boxes) for w in wheels])
        roll = math.atan2(floor[1] - floor[0], 2 * self.body.half_track_m)     # the left side higher: positive
        r = rotation(roll, self.pitch, self.yaw)
        mid = r @ self.axles.mean(0)
        z = float(np.mean(floor + self.body.wheel_radius_m - (self.axles @ r.T)[:, 2]))
        return np.array([self.x - mid[0], self.y - mid[1], z]), r, roll

    def quaternion(self, roll):
        cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(self.pitch / 2),
                                  math.sin(self.pitch / 2), math.cos(self.yaw / 2), math.sin(self.yaw / 2))
        return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def drive(robot, profile, seconds, speed=0.0, yaw_rate=0.0, t0=0.0, pitch=lambda t: 0.0, delay=0.0,
          true_mount=None, noise=0.0, rate=50, camera_hz=15):
    """Advance the true robot and feed the estimator its sensors: state at `rate`, images at
    camera_hz, each `delay` s late."""
    rng = np.random.default_rng(0)
    pending, dt, t = [], 1.0 / rate, t0
    every = round(rate / camera_hz)
    for step in range(int(seconds * rate)):
        t = t0 + step * dt
        previous = robot.pitch
        robot.pitch = pitch(t)
        robot.x += speed * math.cos(robot.yaw) * dt
        robot.y += speed * math.sin(robot.yaw) * dt
        robot.yaw += yaw_rate * dt
        origin, r, roll = robot.pose()
        pitch_rate = (robot.pitch - previous) / dt
        # The wheels roll for the distance travelled, relative to a body that pitches.
        wheel = speed / robot.body.wheel_radius_m - pitch_rate
        profile.update_state(t, STAND, (wheel, wheel), robot.quaternion(roll), pitch_rate)
        if step % every == 0:
            pending.append((t, render(origin, r, true_mount or profile.s.mount, robot.boxes, noise, rng)))
        while pending and pending[0][0] <= t - delay:
            stamp, image = pending.pop(0)
            profile.add_depth(stamp, image, FX, FY, CX, CY)
    return t + dt


def test_the_legs_put_the_axles_where_the_model_has_them():
    points = axles(STAND, Body())
    # sandro_description's stand keyframe, wheel joints in the IMU's level frame.
    np.testing.assert_allclose(points[0], [0.0207, -0.152, -0.2776], atol=1.5e-3)
    np.testing.assert_allclose(points[1], [0.0207, 0.152, -0.2776], atol=1.5e-3)


def test_a_flat_floor_reads_zero_and_the_near_floor_is_unknown_until_driven_over():
    robot, profile = Robot(), HeightProfile()
    t = drive(robot, profile, 1.0)
    heights, known = profile.profile()
    distances = np.array(profile.s.layout.distances_m)
    # Tilted 20 degrees down a D435 sees the floor from about 0.4 m: nearer is not known yet.
    # Standing perfectly still the 1.35 m sample is hit or missed by whole pixel rows (two
    # rows there are 6 cm of floor), so it waits for the drive below.
    assert not known[:, distances <= 0.3].any() and known[:, (distances >= 0.45) & (distances < 1.2)].all()
    assert np.abs(heights).max() < 0.005
    pitch, roll, offset, count = profile.last_fit
    assert abs(pitch) < 2e-3 and abs(roll) < 2e-3 and abs(offset) < 2e-3 and count > 200
    # 0.8 m on, what was seen is under the wheels: everything is known, still flat.
    drive(robot, profile, 1.6, speed=0.5, t0=t)
    heights, known = profile.profile()
    assert known.all() and np.abs(heights).max() < 0.005


def test_a_plank_is_remembered_through_the_blind_zone_and_the_floor_follows_the_wheel():
    robot, profile = Robot([PLANK]), HeightProfile()
    t = drive(robot, profile, 0.5)
    # To 0.3 m before the plank: it lies 0.3-0.5 m ahead of the right wheel, out of view.
    t = drive(robot, profile, (1.2 - 0.0207) / 0.5, speed=0.5, t0=t)
    heights, known = profile.profile()
    k = profile.s.layout.distances_m.index(0.45)
    assert known[:, k].all()
    assert heights[0, k] == pytest.approx(0.03, abs=0.008)      # right track: on the plank
    assert abs(heights[1, k]) < 0.005                           # left track: floor
    assert abs(heights[0, profile.s.layout.distances_m.index(0.80)]) < 0.006     # beyond it: floor
    # Onto the plank with the right wheel: the floor ahead of it is now 3 cm down.
    t = drive(robot, profile, 0.4 / 0.5, speed=0.5, t0=t)
    assert profile.floor[0] == pytest.approx(0.03, abs=0.008) and abs(profile.floor[1]) < 0.005
    heights, known = profile.profile()
    k = profile.s.layout.distances_m.index(0.30)                # 0.3 m ahead: past the plank
    assert known[0, k] and heights[0, k] == pytest.approx(-0.03, abs=0.008)
    assert abs(heights[1, k]) < 0.006
    # And off it again.
    drive(robot, profile, 0.5 / 0.5, speed=0.5, t0=t)
    assert np.abs(profile.floor).max() < 0.008


def test_late_images_of_a_pitching_body_land_where_they_were_taken():
    """The body rocks 3 degrees at 1 Hz while driving and the images arrive 60 ms late: at
    1.3 m a 60 ms old attitude would be 2 cm off."""
    robot, profile = Robot(), HeightProfile()
    rock = lambda t: math.radians(3.0) * math.sin(2 * math.pi * t)
    drive(robot, profile, 3.0, speed=0.4, pitch=rock, delay=0.06, noise=0.002)
    heights, known = profile.profile()
    assert known.all() and np.abs(heights).max() < 0.008


def test_the_floor_beside_the_robot_is_known_only_if_it_was_seen_on_the_way():
    # Turning on the spot from the start: the floor now ahead of the wheels was never in view.
    robot, profile = Robot(), HeightProfile()
    t = drive(robot, profile, 1.0)
    drive(robot, profile, 1.6, yaw_rate=1.0, t0=t)              # about 90 degrees
    heights, known = profile.profile()
    distances = np.array(profile.s.layout.distances_m)
    assert not known[:, distances < 0.4].any() and known[:, distances > 0.8].all()
    assert np.abs(heights).max() < 0.006
    # After driving there, the same turn finds it in the memory: the view is 87 degrees wide.
    robot, profile = Robot(), HeightProfile()
    t = drive(robot, profile, 2.5, speed=0.5)
    drive(robot, profile, 1.6, yaw_rate=1.0, t0=t)
    heights, known = profile.profile()
    assert known.all() and np.abs(heights).max() < 0.006
    # And forgotten when it is old.
    profile.update_state(profile.time + profile.s.max_age_s + 1.0, STAND, (0.0, 0.0),
                         robot.quaternion(0.0), 0.0)
    assert not profile.profile()[1].any()


def test_the_floor_fit_shows_a_mount_that_looks_further_down_than_configured():
    robot, profile = Robot(), HeightProfile()
    real = Mount(pitch_rad=profile.s.mount.pitch_rad + math.radians(2.0))
    drive(robot, profile, 1.0, true_mount=real)
    pitch, roll, offset, _ = profile.last_fit
    assert pitch == pytest.approx(math.radians(2.0), abs=math.radians(0.3)) and abs(roll) < 5e-3


def test_a_level_camera_sees_the_floor_only_from_further():
    """Tilted 20 degrees down, the floor is in view from about 0.4 m ahead of the wheels;
    level, from about 0.6 m."""
    settings = Settings(mount=Mount(pitch_rad=0.0))
    robot, profile = Robot(), HeightProfile(settings)
    drive(robot, profile, 1.0)
    heights, known = profile.profile()
    distances = np.array(settings.layout.distances_m)
    assert not known[:, distances < 0.5].any() and known[:, distances > 0.75].all()
    assert np.abs(heights).max() < 0.005


def test_a_block_reads_as_an_obstacle_and_not_as_a_hole():
    """A 15 cm block and a wall taller than the camera, 0.9 m ahead: the camera sees the block's
    top and the wall's face only, and the floor behind neither. The samples from the face on
    read the obstacle's height, known; without the shadow fill those behind it are unknown,
    which a policy cannot tell from a gap in the map. A 3 cm plank casts no such shadow."""
    from dataclasses import replace
    for height, deep in ((0.15, 0.1), (0.6, 0.1), (0.6, 1.0)):
        robot = Robot(boxes=[(0.9, 0.9 + deep, -1.0, 1.0, height)])
        profile = HeightProfile()
        drive(robot, profile, 1.0)
        heights, known = profile.profile()
        distances = np.asarray(profile.s.layout.distances_m)
        behind = distances > 0.9 + 0.04
        assert known[:, behind].all(), (height, deep, known)
        assert (heights[:, behind] > 0.1).all(), (height, deep, heights)
        ahead = (distances > 0.45) & (distances < 0.9 - 0.06)
        assert known[:, ahead].all() and np.abs(heights[:, ahead]).max() < 0.01
        plain = HeightProfile(replace(profile.s, shadow_m=0.0))
        drive(Robot(boxes=robot.boxes), plain, 1.0)
        assert not plain.profile()[1][:, distances > 0.9 + 0.1].all()
    robot = Robot(boxes=[(0.9, 1.0, -1.0, 1.0, 0.03)])
    profile = HeightProfile()
    drive(robot, profile, 1.0)
    heights, known = profile.profile()
    assert np.abs(heights).max() < 0.045


def test_a_wheel_short_of_a_step_still_stands_on_the_floor():
    """A 5 cm step across both tracks, the tyres 1 cm from its face (the axles 7.7 cm) and an
    odometry that has run 8 cm long, so that the map has the step under the axles. The floor
    under the wheels stays the lower one, and the step still reads 5 cm at the nearest
    sample, where the policy has to act on it; taken from the one cell under the axle, the
    floor rises onto the step and hides it. On the step, the floor follows."""
    from dataclasses import replace
    step = (2.0, 4.0, -1.0, 1.0, 0.05)
    k = Settings().layout.distances_m.index(0.10)
    seen = {}
    for footprint in (Settings().footprint_m, 0.0):
        robot, profile = Robot([step]), HeightProfile(replace(Settings(), footprint_m=footprint))
        t = drive(robot, profile, 0.5)
        t = drive(robot, profile, (2.0 - 0.077 - 0.0207) / 0.5, speed=0.5, t0=t)
        profile.x += 0.08                               # the odometry is long by two cells
        for _ in range(10):
            t += 0.02
            profile.update_state(t, STAND, (0.0, 0.0), robot.quaternion(0.0), 0.0)
        seen[footprint] = (profile.floor.copy(), profile.profile()[0][:, k])
    floor, heights = seen[Settings().footprint_m]
    assert np.abs(floor).max() < 0.008 and heights == pytest.approx(0.05, abs=0.01)
    assert seen[0.0][0].min() > 0.02                    # what the footprint is for
    robot, profile = Robot([step]), HeightProfile()
    t = drive(robot, profile, 0.5)
    drive(robot, profile, 2.4 / 0.5, speed=0.5, t0=t)
    assert profile.floor == pytest.approx(0.05, abs=0.008)


def test_one_bad_image_leaves_no_obstacle_in_the_map():
    """An image with a 20 cm thing 0.3-0.5 m ahead that the next image does not show (a hand,
    a cable, a burst of noise): nothing of it reaches the profile, though the camera cannot
    see the floor there again to correct it. The same thing in two images in a row is there."""
    robot, profile = Robot(), HeightProfile()
    t = drive(robot, profile, 0.5)
    t = drive(robot, profile, 1.0, speed=0.5, t0=t)     # the floor up to the wheels is in the map
    origin, r, _ = robot.pose()
    ghost = render(origin, r, profile.s.mount, [(robot.x + 0.3, robot.x + 0.5, -1.0, 1.0, 0.2)])
    profile.add_depth(t - 0.02, ghost, FX, FY, CX, CY)
    t = drive(robot, profile, 0.5, t0=t)
    heights, known = profile.profile()
    assert np.abs(heights).max() < 0.01, heights
    for _ in range(2):
        profile.add_depth(t - 0.02, ghost, FX, FY, CX, CY)
        t += 0.07
        profile.update_state(t, STAND, (0.0, 0.0), robot.quaternion(0.0), 0.0)
    assert profile.profile()[0].max() > 0.1          # blended with the floor it replaces


def test_a_cell_on_an_edge_reads_the_top_and_not_more():
    """Cells hold floor and plank, or a block's face from the floor to its top: they read the
    top (what a wheel meets), within a few mm, with the camera's noise. Their mean would give
    a 15 cm block as 7, at the limit of what the policy takes for an obstacle."""
    for height in (0.015, 0.03, 0.05, 0.15):
        for start in (0.90, 0.91, 0.92, 0.93):          # the edge anywhere in its cell
            robot = Robot(boxes=[(start, start + 0.3, -1.0, 1.0, height)])
            profile = HeightProfile()
            drive(robot, profile, 1.0, noise=0.006)
            heights, known = profile.profile()
            k = profile.s.layout.distances_m.index(1.05)
            assert known[:, k].all()
            assert heights[:, k] == pytest.approx(height, abs=0.006), (height, start, heights[:, k])
            line, line_known = profile._lookup(
                profile.wheel_points()[0] + np.arange(0.6, 1.3, 0.02)[:, None] * np.array([1.0, 0.0]), profile.time)
            assert line[line_known].max() < height + 0.008, (height, start, line[line_known].max())


# The odometry and the local map ---------------------------------------------

def test_the_odometry_follows_a_curve_and_gives_the_pose_of_any_body_point():
    robot, profile = Robot(), HeightProfile()
    drive(robot, profile, 4.0, speed=0.4, yaw_rate=0.5, pitch=lambda t: 0.08 * math.sin(5.0 * t))
    origin, r, _ = robot.pose()
    offset = np.array([0.027, 0.0, -0.070])                 # base_link in the IMU frame
    position, (roll, pitch, yaw) = profile.pose(offset)
    assert np.allclose(position, origin + r @ offset, atol=0.02)
    assert abs(yaw - robot.yaw) < 0.03 and abs(pitch - robot.pitch) < 1e-6 and abs(roll) < 1e-6
    assert abs(profile.speed - 0.4) < 0.01
    # The body origin stands above the axles at the height the legs give it.
    assert 0.30 < profile.pose()[0][2] < 0.40


def test_a_flat_floor_is_free_and_a_plank_low_enough_to_climb_is_no_obstacle():
    robot, profile = Robot([PLANK]), HeightProfile()
    drive(robot, profile, 1.0, speed=0.3, noise=0.002, pitch=lambda t: 0.05 * math.sin(6.0 * t))
    cells, _ = profile.local_map()
    assert (cells == 0).sum() > 300 and (cells >= 90).sum() == 0
    assert profile.clear_ahead() == 2.0


def test_a_box_ahead_is_an_obstacle_at_its_distance_and_not_beside_the_track():
    box = (1.2, 1.5, -0.3, 0.3, 0.30)
    robot, profile = Robot([box]), HeightProfile()
    drive(robot, profile, 1.0, speed=0.2, noise=0.002)
    cells, corner = profile.local_map()
    cell = profile.s.cell_m
    i, j = np.nonzero(cells >= 90)
    x, y = corner[0] + (i + 0.5) * cell, corner[1] + (j + 0.5) * cell
    # The box's outline (it is lower than the camera, which sees its top) and nothing else.
    assert len(x) >= 10 and np.all((x > 1.2 - 2 * cell) & (x < 1.5 + 2 * cell))
    # (Beside it, the far edge of the floor it hides counts too: up to its shadow's width.)
    assert np.all(np.abs(y) < 0.3 + 4 * cell)
    assert abs(profile.clear_ahead() - (1.2 - robot.x)) < 2 * cell
    # The same box clear of the track (and of the margin) does not stop the robot.
    beside = (1.2, 1.5, 0.30, 0.9, 0.30)
    robot, profile = Robot([beside]), HeightProfile()
    drive(robot, profile, 1.0, speed=0.2, noise=0.002)
    assert (profile.local_map()[0] >= 90).sum() >= 5
    assert profile.clear_ahead() == 2.0


def test_the_edge_of_a_drop_is_an_obstacle():
    # The robot on a platform that ends 1 m ahead: the floor beyond is 12 cm lower.
    platform = (-1.0, 1.0, -2.0, 2.0, 0.12)
    robot, profile = Robot([platform]), HeightProfile()
    drive(robot, profile, 1.0, speed=0.1, noise=0.002)
    assert 0.7 < profile.clear_ahead() < 1.0 - robot.x + 0.25
    # And it is told apart from a box: the cliff guard has its own distance.
    cells, _ = profile.local_map()
    assert (cells == 90).sum() >= 10 and (cells == 100).sum() == 0
    assert profile.clear_fan((0.0,), drops_only=True)[0] == profile.clear_ahead()
    box = Robot([(1.2, 1.5, -0.3, 0.3, 0.30)])
    profile = HeightProfile()
    drive(box, profile, 1.0, speed=0.2, noise=0.002)
    assert (profile.local_map()[0] == 90).sum() == 0 and profile.clear_ahead() < 1.2
    assert profile.clear_fan((0.0,), drops_only=True)[0] == 2.0


def test_a_table_edge_with_the_floor_far_below_is_a_drop():
    """The robot on a table 0.8 m high that ends 1 m ahead. The floor below is outside the
    map's band and, through the edge, beyond the camera's useful range: only the rays that
    go on below the table's top show that there is no floor. Without void_floor the map
    has nothing there, and the robot would drive over the edge."""
    from dataclasses import replace
    table = (-1.0, 1.0, -2.0, 2.0, 0.80)
    robot, profile = Robot([table]), HeightProfile()
    drive(robot, profile, 1.0, speed=0.1, noise=0.002)
    edge = 1.0 - robot.x
    assert edge - 0.12 < profile.clear_fan((0.0,), drops_only=True)[0] < edge + 0.12
    assert profile.clear_ahead() == profile.clear_fan((0.0,), drops_only=True)[0]
    blind = HeightProfile(replace(profile.s, void_floor=False))
    drive(Robot([table]), blind, 1.0, speed=0.1, noise=0.002)
    assert blind.clear_ahead() == 2.0
    # A flat floor has no void, with a rocking body and noise.
    flat = HeightProfile()
    drive(Robot(), flat, 2.0, speed=0.3, noise=0.002, pitch=lambda t: 0.08 * math.sin(6.0 * t))
    assert (flat.local_map()[0] >= 90).sum() == 0


def test_the_fan_finds_the_free_side_of_a_box():
    """A box ahead and to the right: straight on is blocked at its distance, a turn to the
    right no better, a turn to the left free."""
    box = (1.0, 1.3, -0.5, 0.1, 0.30)
    robot, profile = Robot([box]), HeightProfile()
    drive(robot, profile, 1.0, speed=0.1, noise=0.002)
    angles = np.radians([-30.0, 0.0, 30.0])
    right, ahead, left = profile.clear_fan(angles)
    assert ahead == profile.clear_ahead() and abs(ahead - (1.0 - robot.x)) < 0.08
    assert right < 1.3 and left == 2.0
